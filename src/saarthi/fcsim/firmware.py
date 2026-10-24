"""Links to the C flight core: in-process (ctypes), UDP SITL process, or a serial HIL board.

Every link carries the same FCW byte stream. Lockstep: the host sends optional
COMMAND frames plus one SENSOR frame and waits for exactly one ACTUATOR frame.
"""

from __future__ import annotations

import ctypes as C
from pathlib import Path
import socket
import subprocess
import sys
import time

from .wire import ACTUATOR, COMMAND, SENSOR, ActuatorFrame, CommandFrame, SensorFrame, StreamDecoder, encode

ROOT = Path(__file__).resolve().parents[3]
BUILD = ROOT / "firmware" / "build"
LIBRARY = BUILD / ("fc.dll" if sys.platform == "win32" else "libfc.dylib" if sys.platform == "darwin" else "libfc.so")
SITL_EXE = BUILD / ("fc_sitl.exe" if sys.platform == "win32" else "fc_sitl")


class LinkError(RuntimeError):
    pass


class _FrameLink:
    """Shared lockstep framing; subclasses implement _exchange(bytes) -> bytes."""

    def __init__(self) -> None:
        self.seq = 0
        self.decoder = StreamDecoder()

    def _exchange(self, data: bytes) -> bytes:
        raise NotImplementedError

    def step(self, sensor: SensorFrame, command: CommandFrame | None = None) -> ActuatorFrame:
        data = b""
        if command is not None:
            data += encode(COMMAND, self.seq, command.pack()); self.seq += 1
        data += encode(SENSOR, self.seq, sensor.pack()); self.seq += 1
        for kind, _, payload in self.decoder.feed(self._exchange(data)):
            if kind == ACTUATOR:
                return ActuatorFrame.unpack(payload)
        raise LinkError("flight controller returned no ACTUATOR frame")

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class InProcessFirmware(_FrameLink):
    """Load fc.dll and call fc_handle_bytes: deterministic and fast (tests, CI)."""

    def __init__(self, library: str | Path = LIBRARY, params: dict[str, float] | None = None) -> None:
        super().__init__()
        path = Path(library)
        if not path.is_file():
            raise FileNotFoundError(f"{path} not built; run scripts/build_firmware.py")
        if sys.platform == "win32":
            for candidate in (Path("C:/msys64/ucrt64/bin"),):
                if candidate.is_dir():
                    import os
                    os.add_dll_directory(str(candidate))
        self.lib = C.CDLL(str(path))
        self.lib.fc_size.restype = C.c_size_t
        self.lib.fc_init.argtypes = [C.c_void_p]
        self.lib.fc_param_set.argtypes = [C.c_void_p, C.c_char_p, C.c_float]
        self.lib.fc_param_get.argtypes = [C.c_void_p, C.c_char_p, C.POINTER(C.c_float)]
        self.lib.fc_param_count.restype = C.c_int
        self.lib.fc_param_name.argtypes = [C.c_int]
        self.lib.fc_param_name.restype = C.c_char_p
        self.lib.fc_handle_bytes.argtypes = [C.c_void_p, C.c_char_p, C.c_size_t, C.c_void_p, C.c_size_t]
        self.lib.fc_handle_bytes.restype = C.c_size_t
        self.state_bytes = self.lib.fc_size()
        self._state = (C.c_uint64 * ((self.state_bytes + 7) // 8))()
        self._out = C.create_string_buffer(4096)
        if not self.lib.fc_init(self._state):
            raise LinkError("fc_init failed")
        for name, value in (params or {}).items():
            self.set_param(name, value)

    def set_param(self, name: str, value: float) -> None:
        if not self.lib.fc_param_set(self._state, name.encode(), float(value)):
            raise KeyError(f"firmware rejected parameter {name}")

    def get_param(self, name: str) -> float:
        value = C.c_float()
        if not self.lib.fc_param_get(self._state, name.encode(), C.byref(value)):
            raise KeyError(name)
        return value.value

    def parameter_names(self) -> list[str]:
        return [self.lib.fc_param_name(i).decode() for i in range(self.lib.fc_param_count())]

    def _exchange(self, data: bytes) -> bytes:
        written = self.lib.fc_handle_bytes(self._state, data, len(data), self._out, len(self._out))
        return self._out.raw[:written]


class UdpFirmware(_FrameLink):
    """Talk to firmware/build/fc_sitl over loopback UDP (optionally launching it)."""

    def __init__(self, port: int = 14660, *, launch: bool = True, params: dict[str, float] | None = None,
                 timeout_s: float = 1.0) -> None:
        super().__init__()
        self.address = ("127.0.0.1", port)
        self.process = None
        if launch:
            if not SITL_EXE.is_file():
                raise FileNotFoundError(f"{SITL_EXE} not built; run scripts/build_firmware.py")
            arguments = [str(SITL_EXE), str(port)] + [f"{k}={v!r}" for k, v in (params or {}).items()]
            self.process = subprocess.Popen(arguments, stdout=subprocess.PIPE, text=True)
            ready = self.process.stdout.readline() if self.process.stdout else ""
            if not ready.startswith("FC_SITL_READY"):
                self.close()
                raise LinkError(f"fc_sitl did not start: {ready!r}")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout_s)

    def _exchange(self, data: bytes) -> bytes:
        self.sock.sendto(data, self.address)
        try:
            reply, _ = self.sock.recvfrom(4096)
        except socket.timeout as error:
            raise LinkError("no reply from fc_sitl (lockstep timeout)") from error
        return reply

    def close(self) -> None:
        if getattr(self, "sock", None) is not None:
            try:
                self.sock.sendto(b"QUIT", self.address)
            except OSError:
                pass
            self.sock.close()
            self.sock = None
        if self.process is not None:
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
            self.process = None


class SerialFirmware(_FrameLink):
    """HIL: the same frames over USB-CDC/UART to the real board (requires pyserial)."""

    def __init__(self, port: str, baudrate: int = 2_000_000, timeout_s: float = 0.05) -> None:
        super().__init__()
        import serial  # type: ignore[import-not-found]

        self.serial = serial.Serial(port, baudrate=baudrate, timeout=timeout_s)
        self.timeout_s = timeout_s

    def _exchange(self, data: bytes) -> bytes:
        self.serial.write(data)
        deadline = time.perf_counter() + self.timeout_s
        received = b""
        while time.perf_counter() < deadline:
            received += self.serial.read(self.serial.in_waiting or 1)
            if b"\xA5\x5A" in received and len(received) >= 80:
                break
        return received

    def close(self) -> None:
        self.serial.close()
