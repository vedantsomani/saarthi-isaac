"""Saarthi desktop flight simulator (Qt shell + embedded Panda3D view).

Run:  .venv-sim\\Scripts\\python.exe -m saarthi.app.main          (or scripts\\saarthi_sim.bat)
Bench: ... -m saarthi.app.main --autostart --benchmark 120 --world bennett
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
from pathlib import Path
import statistics
import sys
import time

import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

from saarthi.app.host import ROOT, SessionConfig, SimHost
from saarthi.app.view3d import QUALITY, VIEWS, View3D
from saarthi.simcore.fcw_multi import HEALTH_NAMES, NAV_SOURCES
from saarthi.simcore.frames import q_to_euler
from saarthi.simcore.scenario import PRESETS

ORG, APP = "Saarthi", "DesktopSim"
WORLD_LABELS = {"test_range": "Test range (offline, synthetic)",
                "bennett": "Bennett-inspired campus (plan-traced, heights estimated)",
                "indoor": "Indoor GPS-denied course"}
HEALTH_COLOURS = {0: "#2e7d32", 1: "#757575", 2: "#ef6c00", 3: "#c62828", 4: "#c62828", 5: "#6a1b9a"}
VK = {"W": 0x57, "S": 0x53, "A": 0x41, "D": 0x44, "UP": 0x26, "DOWN": 0x28, "LEFT": 0x25, "RIGHT": 0x27,
      "SHIFT": 0x10}


def key_down(code: int) -> bool:
    return bool(ctypes.windll.user32.GetAsyncKeyState(code) & 0x8000) if sys.platform == "win32" else False


class Gamepad:
    """Optional XInput/HID gamepad through Panda3D's device manager."""

    def __init__(self, base) -> None:
        self.device = None
        try:
            from panda3d.core import InputDevice, InputDeviceManager
            mgr = InputDeviceManager.get_global_ptr()
            pads = mgr.get_devices(InputDevice.DeviceClass.gamepad)
            if pads:
                self.device = pads[0]
                base.attachInputDevice(self.device, prefix="pad")
        except Exception:
            self.device = None

    @property
    def name(self) -> str:
        return self.device.name if self.device is not None else "none detected"

    def axes(self):
        if self.device is None:
            return None
        from panda3d.core import InputDevice
        A = InputDevice.Axis
        def ax(a):
            s = self.device.findAxis(a)
            return s.value if s.known else 0.0
        return ax(A.right_x), -ax(A.right_y), ax(A.left_x), -ax(A.left_y)


# ---------------------------------------------------------------------------------------- widgets

def _label(text="", bold=False) -> QtWidgets.QLabel:
    w = QtWidgets.QLabel(text)
    if bold:
        f = w.font(); f.setBold(True); w.setFont(f)
    w.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
    return w


class QuickStart(QtWidgets.QWidget):
    start = QtCore.Signal(object)
    open_recording = QtCore.Signal()

    def __init__(self, settings: QtCore.QSettings) -> None:
        super().__init__()
        self.settings = settings
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(48, 32, 48, 32)
        title = QtWidgets.QLabel("Saarthi Flight Simulator")
        f = title.font(); f.setPointSize(f.pointSize() + 10); f.setBold(True); title.setFont(f)
        outer.addWidget(title)
        outer.addWidget(QtWidgets.QLabel("Quick Start: choose a configuration and fly. Everything runs locally and offline."))
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(QtCore.Qt.AlignRight)
        self.aircraft = QtWidgets.QComboBox(); self.aircraft.addItem("Tarot Iron Man 650-class (PROVISIONAL parameters)")
        self.world = QtWidgets.QComboBox()
        for k, v in WORLD_LABELS.items():
            self.world.addItem(v, k)
        self.environment = QtWidgets.QComboBox()
        for k in PRESETS:
            self.environment.addItem(k.replace("_", " ").title(), k)
        self.controller = QtWidgets.QComboBox()
        self.controller.addItem("Saarthi firmware (fc.c + fcm.c) — software-in-the-loop", "sitl")
        self.navigation = QtWidgets.QComboBox()
        self.navigation.addItem("Camera visual odometry + IMU/baro/mag (declared companion)", "vo")
        self.navigation.addItem("IMU/baro/mag only (expect horizontal drift)", "none")
        self.output = QtWidgets.QComboBox()
        self.output.addItem("G474 safety-MCU functional model", "g474")
        self.output.addItem("Pass-through (no safety model)", "passthrough")
        self.quality = QtWidgets.QComboBox(); self.quality.addItems(list(QUALITY))
        self.fidelity = QtWidgets.QComboBox()
        self.fidelity.addItem("Baseline (validated plant)", "baseline")
        self.fidelity.addItem("Realistic: rotor inflow/drag, vortex ring, Dryden, thermal (PROVISIONAL)", "realistic")
        self.vajra = QtWidgets.QCheckBox("Run VAJRA telemetry link (real implementation over emulated mesh)")
        self.seed = QtWidgets.QSpinBox(); self.seed.setRange(1, 10_000)
        for name, w in (("Aircraft", self.aircraft), ("World", self.world), ("Environment", self.environment),
                        ("Controller", self.controller), ("Navigation", self.navigation), ("Safety MCU", self.output),
                        ("Physics fidelity", self.fidelity), ("Graphics quality", self.quality), ("Network", self.vajra), ("Scenario seed", self.seed)):
            form.addRow(name + ":", w)
        outer.addLayout(form)
        note = QtWidgets.QLabel(
            "Graphics quality never changes physics, sensors, controller or research-camera settings.\n"
            "GPS is disabled. Aircraft mass, inertia and propulsion are provisional estimates (no CAD or bench data).\n"
            "Keys: W/S throttle · A/D yaw · arrows pitch/roll · Enter arm · Backspace disarm · 1-4 modes · "
            "P pause · C camera view · F12 screenshot.")
        note.setWordWrap(True)
        note.setStyleSheet("color: palette(mid);")
        outer.addWidget(note)
        buttons = QtWidgets.QHBoxLayout()
        go = QtWidgets.QPushButton("Start flight"); go.setDefault(True); go.setMinimumHeight(36)
        rec = QtWidgets.QPushButton("Open recording…")
        reset = QtWidgets.QPushButton("Reset to defaults")
        buttons.addWidget(go); buttons.addWidget(rec); buttons.addStretch(1); buttons.addWidget(reset)
        outer.addLayout(buttons)
        outer.addStretch(1)
        go.clicked.connect(self._start)
        rec.clicked.connect(self.open_recording.emit)
        reset.clicked.connect(self.reset_defaults)
        self._load()

    def _combo(self, combo, value):
        i = combo.findData(value)
        if i < 0:
            i = combo.findText(str(value))
        if i >= 0:
            combo.setCurrentIndex(i)

    def _load(self) -> None:
        s = self.settings
        self._combo(self.world, s.value("world", "test_range"))
        self._combo(self.environment, s.value("environment", "calm"))
        self._combo(self.navigation, s.value("navigation", "vo"))
        self._combo(self.output, s.value("output", "g474"))
        self._combo(self.quality, s.value("quality", "Balanced"))
        self._combo(self.fidelity, s.value("fidelity", "baseline"))
        self.vajra.setChecked(s.value("vajra", "true") in (True, "true"))
        self.seed.setValue(int(s.value("seed", 1)))

    def reset_defaults(self) -> None:
        for k in ("world", "environment", "navigation", "output", "quality", "fidelity", "vajra", "seed", "view"):
            self.settings.remove(k)
        self._load()

    def config(self) -> SessionConfig:
        return SessionConfig(world=self.world.currentData(), environment=self.environment.currentData(),
                             navigation=self.navigation.currentData(), seed=self.seed.value(),
                             quality=self.quality.currentText(), output_stage=self.output.currentData(),
                             vajra=self.vajra.isChecked(), fidelity=self.fidelity.currentData())

    def _start(self) -> None:
        c = self.config()
        s = self.settings
        s.setValue("world", c.world); s.setValue("environment", c.environment); s.setValue("navigation", c.navigation)
        s.setValue("output", c.output_stage); s.setValue("quality", c.quality); s.setValue("vajra", c.vajra)
        s.setValue("seed", c.seed); s.setValue("fidelity", c.fidelity)
        self.start.emit(c)


class ViewHost(QtWidgets.QWidget):
    """Native child surface for the Panda3D window."""
    resized = QtCore.Signal(int, int)

    def __init__(self) -> None:
        super().__init__()
        self.setAttribute(QtCore.Qt.WA_NativeWindow, True)
        self.setAttribute(QtCore.Qt.WA_PaintOnScreen, True)
        self.setMinimumSize(640, 360)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)

    def paintEngine(self):
        return None

    def physical_size(self):
        r = self.devicePixelRatioF()
        return int(self.width() * r), int(self.height() * r)

    def resizeEvent(self, e):
        self.resized.emit(*self.physical_size())
        super().resizeEvent(e)


class TelemetryPanel(QtWidgets.QWidget):
    def __init__(self) -> None:
        super().__init__()
        lay = QtWidgets.QVBoxLayout(self)
        grid = QtWidgets.QGridLayout()
        self.values = {}
        rows = ["Mode", "Armed", "Attitude (est) r/p/y deg", "Position (est) N/E m", "Height (est, above takeoff, baro-fused)",
                "Velocity (est) N/E/D m/s", "Nav source", "VO quality / tracked", "Battery", "Motors (ESC)", "G474 state",
                "Parachute", "Link (VAJRA)", "Sim time / RTF"]
        for i, r in enumerate(rows):
            grid.addWidget(_label(r, bold=True), i, 0)
            self.values[r] = _label("—")
            grid.addWidget(self.values[r], i, 1)
        lay.addLayout(grid)
        lay.addWidget(_label("Sensor health (firmware view)", bold=True))
        hg = QtWidgets.QGridLayout()
        self.health = []
        names = ["IMU0 ICM-45686", "IMU1 ISM330DHCX", "IMU2 BMI088", "IMU3 ICM-42688-P (G474)",
                 "BARO0 ICP-20100", "BARO1 BMP581", "BARO2 BMP390 (G474)", "MAG0 MMC5983MA"]
        for i, n in enumerate(names):
            w = QtWidgets.QLabel(n)
            w.setAlignment(QtCore.Qt.AlignCenter)
            w.setMinimumHeight(26)
            hg.addWidget(w, i // 4, i % 4)
            self.health.append(w)
        lay.addLayout(hg)
        self.debug_truth = QtWidgets.QCheckBox("Show ground truth (DEBUG — never used by the controller)")
        lay.addWidget(self.debug_truth)
        self.truth = _label("")
        self.truth.setStyleSheet("color: #b71c1c;")
        lay.addWidget(self.truth)
        self.plot = pg.PlotWidget(background=None)
        self.plot.setLabel("left", "height above takeoff", "m")
        self.plot.setLabel("bottom", "sim time", "s")
        self.plot.addLegend()
        self.curve_est = self.plot.plot(pen=pg.mkPen("#1565c0", width=2), name="estimate")
        self.curve_truth = self.plot.plot(pen=pg.mkPen("#c62828", width=1, style=QtCore.Qt.DashLine), name="truth (debug)")
        lay.addWidget(self.plot, 1)
        self.hist_t, self.hist_est, self.hist_truth = [], [], []

    def update_from(self, host: SimHost) -> None:
        sim, a, h = host.sim, host.sim.actuator, host.sim.health
        if a is None:
            return
        V = self.values
        V["Mode"].setText(a.mode_name + ("  (fallback)" if a.has("MODE_FALLBACK") else "") + ("  FAILSAFE" if a.has("FAILSAFE") else ""))
        V["Armed"].setText(("ARMED" if a.armed else "disarmed") + ("  ARM DENIED" if a.has("ARM_DENIED") else ""))
        r, p, y = (math.degrees(x) for x in q_to_euler(a.q))
        V["Attitude (est) r/p/y deg"].setText(f"{r:6.1f} {p:6.1f} {y:6.1f}")
        V["Position (est) N/E m"].setText(f"{a.pos_ned[0]:7.2f} {a.pos_ned[1]:7.2f}")
        V["Height (est, above takeoff, baro-fused)"].setText(f"{-a.pos_ned[2]:6.2f} m")
        V["Velocity (est) N/E/D m/s"].setText("{:5.2f} {:5.2f} {:5.2f}".format(*a.vel_ned))
        V["Nav source"].setText(NAV_SOURCES.get(h.nav_source, "?") + ("  (ODOM_OK)" if a.has("ODOM_OK") else ""))
        comp = host.companion
        if comp is not None and comp.last_result is not None:
            r_ = comp.last_result
            V["VO quality / tracked"].setText(f"{r_.quality:3d} / {r_.tracked:3d}  {'OK' if r_.ok else r_.reason}")
        else:
            V["VO quality / tracked"].setText("not configured")
        b = sim.vehicle.battery
        V["Battery"].setText(f"{b.voltage:5.2f} V  {b.current:5.1f} A  {100 * b.soc:5.1f} %  ({b.cell_voltage:.2f} V/cell)")
        V["Motors (ESC)"].setText("  ".join(f"{m * 100:4.0f}%" for m in sim.esc[0]) + ("  ARMED" if sim.esc[1] else "  safe"))
        V["G474 state"].setText(host.stage.status().get("state", "?") if host.stage else "pass-through")
        V["Parachute"].setText(f"{host.chute.state}  {host.chute.outcome or ''}" if host.chute else "not fitted")
        ns = host.vajra_status
        V["Link (VAJRA)"].setText(f"{ns.get('state')}  tx {ns.get('telemetry_sent', 0)}")
        V["Sim time / RTF"].setText(f"{sim.t:8.2f} s  RTF {host.real_time_factor:4.2f}  overloads {host.overload_frames}")
        codes = list(h.imu) + list(h.baro) + [h.mag]
        used = [(h.imu_used_mask >> i) & 1 for i in range(4)] + [(h.baro_used_mask >> i) & 1 for i in range(3)] + [h.mag == 0]
        for w, c, u in zip(self.health, codes, used):
            w.setStyleSheet(f"background:{HEALTH_COLOURS.get(c, '#000')}; color:white; border-radius:4px;")
            w.setToolTip(HEALTH_NAMES.get(c, "?") + (" · used" if u else " · not used"))
        if self.debug_truth.isChecked():
            t = sim.vehicle.s
            self.truth.setText("TRUTH  N/E/D {:.2f} {:.2f} {:.2f}".format(*t.pos))
        else:
            self.truth.setText("")
        self.hist_t.append(sim.t)
        self.hist_est.append(-a.pos_ned[2])
        self.hist_truth.append(-(sim.vehicle.s.pos[2] - host.sim_config.start_ned[2]) - 0.24)
        if len(self.hist_t) > 1200:
            del self.hist_t[:200], self.hist_est[:200], self.hist_truth[:200]
        self.curve_est.setData(self.hist_t, self.hist_est)
        if self.debug_truth.isChecked():
            self.curve_truth.setData(self.hist_t, self.hist_truth)
        else:
            self.curve_truth.setData([], [])


class CameraPanel(QtWidgets.QWidget):
    def __init__(self) -> None:
        super().__init__()
        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(_label("SIMULATED onboard FPV camera (1280×720, 30 Hz, pinhole + radial distortion, noise)", bold=True))
        self.fpv = QtWidgets.QLabel(); self.fpv.setMinimumSize(320, 180); self.fpv.setAlignment(QtCore.Qt.AlignCenter)
        self.fpv.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        lay.addWidget(self.fpv, 3)
        lay.addWidget(_label("SIMULATED downward nav camera (320×240 mono, VO input)", bold=True))
        self.nav = QtWidgets.QLabel(); self.nav.setFixedSize(320, 240)
        lay.addWidget(self.nav)
        self.info = _label("")
        lay.addWidget(self.info)
        self.latency_ms: list[float] = []
        self.seq = 0
        self.shown = 0
        self.dropped = 0
        from concurrent.futures import ThreadPoolExecutor
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="camera-post")
        self.pending = None   # (future, render_wall): bounded queue of one

    def show_frames(self, view: View3D, sim_t: float, render_wall: float) -> None:
        """Grab on the frame thread (GPU copy), post-process on the worker, display when ready.
        Latency = end of the render that produced the frame -> pixmap set (local, no network)."""
        cam = view.cameras["fpv"]
        if self.pending is not None and not self.pending[0].done():
            self.dropped += 1                # worker busy: drop this capture (counted)
        else:
            frame = cam.grab(sim_t)
            if frame is not None:
                self.pending = (self.pool.submit(cam.finish, frame), render_wall)
        nav = view.cameras["nav"]
        if view.frame_count % 4 == 0 and nav.tex.hasRamImage():
            f = nav.grab(view.last_render_t)
            if f is not None:
                im = np.ascontiguousarray(f.image[..., 1])
                q = QtGui.QImage(im.data, im.shape[1], im.shape[0], im.strides[0], QtGui.QImage.Format_Grayscale8)
                self.nav.setPixmap(QtGui.QPixmap.fromImage(q.copy()))

    def poll(self) -> None:
        if self.pending is None or not self.pending[0].done():
            return
        future, render_wall = self.pending
        self.pending = None
        fpv = future.result()
        img = fpv.image
        q = QtGui.QImage(img.data, img.shape[1], img.shape[0], img.strides[0], QtGui.QImage.Format_RGB888)
        self.fpv.setPixmap(QtGui.QPixmap.fromImage(q).scaled(self.fpv.size(), QtCore.Qt.KeepAspectRatio,
                                                              QtCore.Qt.FastTransformation))
        self.seq = fpv.seq
        self.shown += 1
        self.latency_ms.append((time.perf_counter() - render_wall) * 1e3)
        self.latency_ms = self.latency_ms[-300:]
        lat = sorted(self.latency_ms)
        self.info.setText(f"seq {self.seq}  capture t={fpv.t_capture:.3f} s (exposure midpoint)  shown {self.shown}  "
                          f"dropped {self.dropped}  render→display p50 {lat[len(lat) // 2]:.1f} ms  "
                          f"p95 {lat[int(0.95 * (len(lat) - 1))]:.1f} ms")


class EngineeringPanel(QtWidgets.QWidget):
    inject = QtCore.Signal(str)

    def __init__(self) -> None:
        super().__init__()
        lay = QtWidgets.QVBoxLayout(self)
        self.lay = lay
        lay.addWidget(_label("Fault injection (logged with injection time; detection is the firmware's job)", bold=True))
        grid = QtWidgets.QGridLayout()
        faults = [("imu2_bias", "IMU2 gyro bias jump"), ("imu0_freeze", "IMU0 frozen 5 s"), ("imu3_dropout", "IMU3 dropout 3 s"),
                  ("baro1_drift", "BARO1 +25 m drift"), ("spi5_stall", "H7 SPI5 bus stall 1 s"), ("vibration", "Vibration ×5 (common)"),
                  ("pressure_gust", "Pressure disturbance (common)"), ("mag_interference", "Mag interference (common)"),
                  ("motor0_fail", "Motor 0 failure"), ("h7_freeze", "H7 freeze"), ("h7_reset", "H7 reset 0.5 s"),
                  ("link_loss", "H7↔G474 link loss 0.5 s")]
        for i, (key, text) in enumerate(faults):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(lambda _=False, k=key: self.inject.emit(k))
            grid.addWidget(b, i // 3, i % 3)
        lay.addLayout(grid)
        self.log = QtWidgets.QPlainTextEdit(); self.log.setReadOnly(True); self.log.setMaximumBlockCount(400)
        lay.addWidget(self.log, 1)

    def set_host(self, host: SimHost) -> None:
        lay = self.lay
        lay.addWidget(_label("Aircraft parameters (provenance and status from the config file)", bold=True))
        table = QtWidgets.QTableWidget(0, 3)
        table.setHorizontalHeaderLabels(["Parameter", "Value", "Status / source"])
        raw = host.sim.params.raw
        def add(name, item):
            r = table.rowCount(); table.insertRow(r)
            if isinstance(item, dict) and "value" in item:
                val, st = item["value"], f"{item.get('status', '')} {item.get('source', '')}"
            else:
                val, st = item, ""
            for c, txt in enumerate((name, str(val), st)):
                table.setItem(r, c, QtWidgets.QTableWidgetItem(txt))
        for sec in ("mass", "rotors", "motor_esc", "battery", "aero"):
            for k, v in raw.get(sec, {}).items():
                if k not in ("layout", "ocv_curve"):
                    add(f"{sec}.{k}", v)
        table.horizontalHeader().setStretchLastSection(True)
        table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        lay.addWidget(table, 2)
        labels = host.integration_labels()
        lay.addWidget(_label("\n".join(f"{k}: {v}" for k, v in labels.items())))


class NetworkPanel(QtWidgets.QWidget):
    def __init__(self) -> None:
        super().__init__()
        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(_label("VAJRA mesh: ground ↔ relay ↔ drone (emulated links; real VAJRA endpoints)", bold=True))
        self.state = _label("")
        lay.addWidget(self.state)
        self.links = QtWidgets.QTableWidget(0, 7)
        self.links.setHorizontalHeaderLabels(["Link", "sent", "delivered", "lost", "corrupted", "duplicated", "queue drops"])
        self.links.horizontalHeader().setStretchLastSection(True)
        lay.addWidget(self.links)
        lay.addWidget(_label("Authentication / rejection events", bold=True))
        self.events = QtWidgets.QPlainTextEdit(); self.events.setReadOnly(True)
        lay.addWidget(self.events, 1)
        lay.addWidget(_label("Host Python measurements; not STM32 or radio performance.", False))

    def update_from(self, snap: dict) -> None:
        hs = snap.get("handshake") or {}
        text = f"State: {snap.get('state')}"
        if hs:
            text += (f" · handshake sim {hs.get('sim_time_s', 0):.3f} s, host CPU {1e3 * hs.get('host_time_s', 0):.1f} ms, "
                     f"retransmits {hs.get('retransmits')}")
        text += f" · telemetry packets {snap.get('telemetry_sent', 0)} ({snap.get('telemetry_bytes', 0)} B)"
        if snap.get("reason"):
            text += f"\nReason: {snap['reason']}"
        self.state.setText(text)
        links = snap.get("links", {})
        self.links.setRowCount(len(links))
        for r, (name, c) in enumerate(links.items()):
            for col, v in enumerate([name] + [c.get(k, 0) for k in ("sent", "delivered", "lost", "corrupted", "duplicated", "dropped_queue")]):
                self.links.setItem(r, col, QtWidgets.QTableWidgetItem(str(v)))
        rej = snap.get("rejections", [])
        self.events.setPlainText("\n".join(f"t={e['t_s']:.3f} {e['side']} {e['kind']}: {e['reason']}" for e in rej) or "none")


class AnalysisPanel(QtWidgets.QWidget):
    """Recorded flights: plots, events, and STATE PLAYBACK (recorded states, not re-simulation)."""
    playback = QtCore.Signal(object)

    def __init__(self) -> None:
        super().__init__()
        lay = QtWidgets.QVBoxLayout(self)
        top = QtWidgets.QHBoxLayout()
        self.open_btn = QtWidgets.QPushButton("Open recording…")
        self.path = _label("No recording loaded")
        top.addWidget(self.open_btn); top.addWidget(self.path, 1)
        lay.addLayout(top)
        self.plot = pg.PlotWidget(background=None)
        self.plot.addLegend()
        self.plot.setLabel("bottom", "sim time", "s"); self.plot.setLabel("left", "horizontal position error", "m")
        lay.addWidget(self.plot, 2)
        self.plot2 = pg.PlotWidget(background=None)
        self.plot2.addLegend()
        self.plot2.setLabel("left", "height", "m")
        lay.addWidget(self.plot2, 2)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider.setEnabled(False)
        lay.addWidget(_label("State playback (drives the 3D view from the recording; live simulation is paused)", bold=True))
        lay.addWidget(self.slider)
        self.events = QtWidgets.QPlainTextEdit(); self.events.setReadOnly(True)
        lay.addWidget(self.events, 1)
        self.export_btn = QtWidgets.QPushButton("Export plots (PNG)")
        lay.addWidget(self.export_btn)
        self.rows, self.idx = [], {}
        self.open_btn.clicked.connect(self.choose)
        self.slider.valueChanged.connect(self._scrub)
        self.export_btn.clicked.connect(self.export)
        self.directory = None

    def choose(self) -> None:
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Open recording directory", str(ROOT / "logs" / "sim"))
        if d:
            self.load(Path(d))

    def load(self, directory: Path) -> None:
        from saarthi.simcore.recorder import load_trace
        header, rows = load_trace(directory)
        self.rows, self.idx, self.directory = rows, {n: i for i, n in enumerate(header)}, directory
        i = self.idx
        t = [r[i["t"]] for r in rows]
        home = (rows[0][i["truth_n"]], rows[0][i["truth_e"]], rows[0][i["truth_d"]])
        err = [math.hypot(r[i["est_n"]] - (r[i["truth_n"]] - home[0]), r[i["est_e"]] - (r[i["truth_e"]] - home[1])) for r in rows]
        self.plot.clear(); self.plot2.clear()
        self.plot.plot(t, err, pen=pg.mkPen("#6a1b9a", width=2), name="|est - truth| (truth withheld from controller)")
        self.plot2.plot(t, [-r[i["est_d"]] for r in rows], pen=pg.mkPen("#1565c0", width=2), name="estimate")
        self.plot2.plot(t, [-(r[i["truth_d"]] - home[2]) for r in rows], pen=pg.mkPen("#c62828", style=QtCore.Qt.DashLine), name="truth")
        events = json.loads((directory / "events.json").read_text(encoding="utf-8")) if (directory / "events.json").exists() else []
        self.events.setPlainText("\n".join(json.dumps(e, default=str) for e in events))
        for e in events:
            te = e.get("t", e.get("t_injected"))
            if isinstance(te, (int, float)):
                self.plot.addItem(pg.InfiniteLine(te, pen=pg.mkPen("#ef6c00", style=QtCore.Qt.DotLine)))
        self.slider.setRange(0, len(rows) - 1)
        self.slider.setEnabled(True)
        self.path.setText(f"{directory}  ({len(rows)} samples, {t[-1]:.1f} s) — STATE PLAYBACK, not re-simulation")

    def _scrub(self, k: int) -> None:
        if self.rows:
            self.playback.emit((self.rows[k], self.idx))

    def export(self) -> None:
        if self.directory is None:
            return
        import pyqtgraph.exporters as ex
        for name, p in (("error", self.plot), ("height", self.plot2)):
            ex.ImageExporter(p.plotItem).export(str(self.directory / f"analysis_{name}.png"))
        self.path.setText(self.path.text() + "  · exported PNGs")


# ---------------------------------------------------------------------------------------- main window

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, args) -> None:
        super().__init__()
        self.args = args
        self.settings = QtCore.QSettings(ORG, APP)
        self.setWindowTitle("Saarthi Flight Simulator")
        self.stack = QtWidgets.QStackedWidget()
        self.setCentralWidget(self.stack)
        self.quick = QuickStart(self.settings)
        self.stack.addWidget(self.quick)
        self.quick.start.connect(self.start_session)
        self.quick.open_recording.connect(self.open_recording_only)
        self.host = None
        self.view = None
        self.timer = QtCore.QTimer(self)
        self.timer.setTimerType(QtCore.Qt.PreciseTimer)
        self.timer.timeout.connect(self.frame)
        self.last = time.perf_counter()
        self.frame_ms: list[float] = []
        self.status = QtWidgets.QLabel()
        self.statusBar().addPermanentWidget(self.status, 1)
        self.playback_mode = False
        self.bench = None
        self._fpv_t = -1.0
        self.flight_page = None
        self.smoke = None
        geo = self.settings.value("geometry")
        if geo:
            self.restoreGeometry(geo)
        else:
            self.resize(1600, 960)

    # ------------------------------------------------------------------ session
    def build_flight_page(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(0, 0, 0, 0)
        tb = QtWidgets.QToolBar()
        tb.setToolButtonStyle(QtCore.Qt.ToolButtonTextOnly)
        def act(text, fn, tip=""):
            a = tb.addAction(text); a.triggered.connect(fn); a.setToolTip(tip); return a
        act("◀ Quick Start", self.end_session)
        tb.addSeparator()
        act("Arm", lambda: self.host.arm(), "Enter"); act("Disarm", lambda: self.host.disarm(), "Backspace (on ground)")
        act("Kill", lambda: self.host.kill(), "Immediate motor stop")
        act("Takeoff", self.takeoff, "ALT_HOLD, climb ~3 m")
        for i, m in enumerate(("STABILIZE", "ALT_HOLD", "POS_HOLD", "LAND")):
            act(m.replace("_", " ").title(), lambda _=False, m=m: self.host.set_mode(m), f"key {i + 1}")
        act("Parachute", self.deploy, "Request deployment through the G474 path")
        tb.addSeparator()
        self.pause_act = act("Pause", self.toggle_pause, "P"); act("Step", lambda: self.host.step_once(), "One control period")
        act("Reset", self.reset, "Restart this scenario")
        self.rec_act = act("● Record", self.toggle_record)
        act("Screenshot", self.screenshot, "F12")
        tb.addSeparator()
        tb.addWidget(QtWidgets.QLabel(" View: "))
        self.view_combo = QtWidgets.QComboBox(); self.view_combo.addItems(VIEWS)
        self.view_combo.setCurrentText(self.settings.value("view", "Chase"))
        tb.addWidget(self.view_combo)
        lay.addWidget(tb)
        split = QtWidgets.QSplitter()
        self.view_host = ViewHost()
        split.addWidget(self.view_host)
        self.tabs = QtWidgets.QTabWidget()
        split.addWidget(self.tabs)
        split.setStretchFactor(0, 3); split.setStretchFactor(1, 2)
        lay.addWidget(split, 1)
        return page

    def _make_panels(self) -> None:
        """Fresh panels per session; the page and its native 3D surface persist across sessions
        (the Panda3D window is parented to that surface and must not lose its parent)."""
        while self.tabs.count():
            w = self.tabs.widget(0)
            self.tabs.removeTab(0)
            if hasattr(w, "pool"):
                w.pool.shutdown(wait=False)
            w.deleteLater()
        self.telemetry = TelemetryPanel()
        self.camera_panel = CameraPanel()
        self.engineering = EngineeringPanel()
        self.network = NetworkPanel()
        self.analysis = AnalysisPanel()
        for w, n in ((self.telemetry, "Telemetry"), (self.camera_panel, "Camera"), (self.engineering, "Engineering"),
                     (self.network, "Network"), (self.analysis, "Analysis")):
            self.tabs.addTab(w, n)
        self.engineering.inject.connect(self.inject)
        self.analysis.playback.connect(self.show_playback)

    def start_session(self, cfg: SessionConfig) -> None:
        self.statusBar().showMessage("Building world…")
        QtWidgets.QApplication.processEvents()
        from saarthi.simcore import worlds as world_catalog
        from saarthi.simcore.vehicle import AircraftParams
        world = world_catalog.load(cfg.world)
        self.host = None
        self.playback_mode = False
        if self.flight_page is None:
            self.flight_page = self.build_flight_page()
            self.stack.addWidget(self.flight_page)
        self._make_panels()
        self.stack.setCurrentWidget(self.flight_page)
        QtWidgets.QApplication.processEvents()
        if self.view is None:
            self.view = View3D(int(self.view_host.winId()), self.view_host.physical_size(), cfg.quality)
            self.view_host.resized.connect(self.view.resize)
        elif cfg.quality != self.view.quality:
            QtWidgets.QMessageBox.information(
                self, "Graphics quality",
                f"Graphics quality '{cfg.quality}' takes effect after restarting the simulator; "
                f"this session keeps '{self.view.quality}'.")
        self.view.resize(*self.view_host.physical_size())
        self.view.load(world, AircraftParams.load(), PRESETS[cfg.environment]["visual"])
        # The companion VO reads the nav camera rendered by this view (one Panda3D context per process).
        self.host = SimHost(cfg, renderer=self.view, world=world)
        self.engineering.set_host(self.host)
        self.gamepad = Gamepad(self.view.base)
        self.driver = self.view.renderer_driver_string()
        if "NVIDIA" not in self.driver:
            QtWidgets.QMessageBox.warning(self, "GPU", f"Rendering on: {self.driver}\nThe discrete NVIDIA GPU is not in use.")
        self.last = time.perf_counter()
        self.frame_ms.clear()
        self.timer.start(4)
        self.statusBar().showMessage(f"Ready. GPU: {self.driver}. Gamepad: {self.gamepad.name}", 8000)
        if self.args.benchmark:
            self.bench = Benchmark(self, self.args.benchmark)
        if getattr(self.args, "smoke", False) and self.smoke is None:
            self.smoke = Smoke(self)

    def _parent_props(self):
        from panda3d.core import WindowProperties
        wp = WindowProperties()
        wp.setParentWindow(int(self.view_host.winId()))
        wp.setOrigin(0, 0)
        wp.setSize(*self.view_host.physical_size())
        return wp

    def end_session(self) -> None:
        self.timer.stop()
        if self.host:
            self.host.sim.close()
        self.stack.setCurrentWidget(self.quick)   # flight page and 3D surface are kept for the next session
        self.host = None

    def open_recording_only(self) -> None:
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Open recording directory", str(ROOT / "logs" / "sim"))
        if not d:
            return
        cfg = self.quick.config()
        cfg.vajra = False
        cfg.navigation = "none"
        self.start_session(cfg)
        self.analysis.load(Path(d))
        self.tabs.setCurrentWidget(self.analysis)
        self.toggle_pause(force=True)

    # ------------------------------------------------------------------ actions
    def takeoff(self) -> None:
        """Arm at zero throttle (the firmware denies arming above 10 % in ALT_HOLD), then climb ~4 s."""
        self.host.set_mode("ALT_HOLD")
        self.host.pilot.throttle = 0.0
        self.host.arm()
        self._takeoff_pending = True
        self._takeoff_until = 0.0

    def deploy(self) -> None:
        ok = self.host.deploy_parachute()
        self.engineering.log.appendPlainText(f"t={self.host.sim.t:.2f} parachute request: {'accepted' if ok else 'rejected (state ' + (self.host.chute.state if self.host.chute else 'n/a') + ')'}")

    def toggle_pause(self, force=None) -> None:
        self.host.paused = (not self.host.paused) if force is None else force
        self.pause_act.setText("Resume" if self.host.paused else "Pause")

    def reset(self) -> None:
        self.host.reset()
        if self.host.companion is not None:
            self.host.companion.renderer = self.view
            self.host.companion.camera = self.view.cameras["nav"]
        self.view.observer = None
        self.playback_mode = False
        self.telemetry.hist_t.clear(); self.telemetry.hist_est.clear(); self.telemetry.hist_truth.clear()

    def toggle_record(self) -> None:
        if not self.host.recording:
            self.host.recording = True
            self.rec_act.setText("■ Stop recording")
        else:
            self.host.recording = False
            out = self.host.save_recording()
            self.rec_act.setText("● Record")
            self.engineering.log.appendPlainText(f"recording saved: {out}")
            self.analysis.load(out)

    def screenshot(self) -> None:
        out = ROOT / "logs" / "screenshots"
        out.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.view.screenshot(out / f"view_{stamp}.png")
        self.grab().save(str(out / f"window_{stamp}.png"))
        self.statusBar().showMessage(f"Saved screenshots to {out}", 5000)

    def inject(self, name: str) -> None:
        self.engineering.log.appendPlainText(f"t={self.host.sim.t:.3f} {self.host.inject(name)}")

    def show_playback(self, payload) -> None:
        row, i = payload
        self.toggle_pause(force=True)
        self.playback_mode = True
        from saarthi.simcore.frames import q_from_euler
        s = self.host.sim.vehicle.s
        s.pos = (row[i["truth_n"]], row[i["truth_e"]], row[i["truth_d"]])
        s.q = q_from_euler(row[i["truth_roll"]], row[i["truth_pitch"]], row[i["truth_yaw"]])
        self.host.sim.vehicle.rotor_omega = [row[i[f"rotor{k}"]] for k in range(4)]
        self.statusBar().showMessage(f"STATE PLAYBACK t={row[i['t']]:.2f} s (recorded states; press Reset to resume live flight)")

    # ------------------------------------------------------------------ input
    def poll_input(self) -> None:
        if self.host is None:
            return
        if not self.isActiveWindow():
            # Keyboard is ignored when unfocused, but scripted takeoff must still progress.
            if getattr(self, "_takeoff_pending", False) or getattr(self, "_takeoff_until", 0) > self.host.sim.t:
                a = self.host.sim.actuator
                armed = bool(a and a.armed)
                if self._takeoff_pending and armed:
                    self._takeoff_pending = False
                    self._takeoff_until = self.host.sim.t + 4.0
                self.host.pilot.throttle = 0.85 if armed and self._takeoff_until > self.host.sim.t else (0.5 if armed else 0.0)
            return
        p = self.host.pilot
        pad = self.gamepad.axes() if self.gamepad else None
        if pad is not None and any(abs(v) > 0.08 for v in pad):
            p.roll, p.pitch, p.yaw, thr = pad
            p.throttle = (thr + 1) / 2
            return
        p.roll = (key_down(VK["RIGHT"]) - key_down(VK["LEFT"])) * 0.6
        p.pitch = (key_down(VK["UP"]) - key_down(VK["DOWN"])) * 0.6
        p.yaw = (key_down(VK["D"]) - key_down(VK["A"])) * 0.7
        if p.mode == "STABILIZE":
            step = 0.01
            p.throttle = min(1.0, max(0.0, p.throttle + step * (key_down(VK["W"]) - key_down(VK["S"]))))
        else:
            armed = bool(self.host.sim.actuator and self.host.sim.actuator.armed)
            centre = 0.5 if armed else 0.0
            p.throttle = centre + 0.35 * key_down(VK["W"]) - (0.35 if centre else 0.0) * key_down(VK["S"])
            if getattr(self, "_takeoff_pending", False) and armed:
                self._takeoff_pending = False
                self._takeoff_until = self.host.sim.t + 4.0
            if armed and getattr(self, "_takeoff_until", 0) > self.host.sim.t:
                p.throttle = 0.85

    def keyPressEvent(self, e) -> None:
        if self.host is None:
            return super().keyPressEvent(e)
        k = e.key()
        modes = {QtCore.Qt.Key_1: "STABILIZE", QtCore.Qt.Key_2: "ALT_HOLD", QtCore.Qt.Key_3: "POS_HOLD", QtCore.Qt.Key_4: "LAND"}
        if k in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
            self.host.arm()
        elif k == QtCore.Qt.Key_Backspace:
            self.host.disarm()
        elif k in modes:
            self.host.set_mode(modes[k])
        elif k == QtCore.Qt.Key_P:
            self.toggle_pause()
        elif k == QtCore.Qt.Key_C:
            self.view_combo.setCurrentIndex((self.view_combo.currentIndex() + 1) % len(VIEWS))
        elif k == QtCore.Qt.Key_F12:
            self.screenshot()
        else:
            super().keyPressEvent(e)

    # ------------------------------------------------------------------ frame loop
    def frame(self) -> None:
        now = time.perf_counter()
        dt = now - self.last
        self.last = now
        if self.host is None or self.view is None:
            return
        self.poll_input()
        if self.bench:
            self.bench.drive(dt)
        if not self.playback_mode:
            self.host.advance(dt)
        self.view.view_mode = self.view_combo.currentText()
        now_t = self.host.sim.t
        camera_tab = self.tabs.currentWidget() is self.camera_panel
        want_fpv = camera_tab and (now_t - self._fpv_t >= 1.0 / 30.0 - 1e-6)
        self.view.draw(self.host.sim, dt, want_fpv=camera_tab or self.view.view_mode == "FPV camera",
                       want_nav=self.host.companion is not None)
        render_wall = time.perf_counter()
        self.frame_ms.append(dt * 1e3)
        if len(self.frame_ms) > 600:
            del self.frame_ms[:100]
        fc = self.view.frame_count
        self.camera_panel.poll()
        if want_fpv:
            self._fpv_t = now_t
            self.camera_panel.show_frames(self.view, now_t, render_wall)
        elif fc % 3 == 0:
            if self.tabs.currentWidget() is self.telemetry:
                self.telemetry.update_from(self.host)
            elif self.tabs.currentWidget() is self.network and fc % 30 == 0:
                self.network.update_from(self.host.network_snapshot())
        if fc % 30 == 0:
            ft = sorted(self.frame_ms)
            p95 = ft[int(0.95 * (len(ft) - 1))]
            self.status.setText(f"t {self.host.sim.t:7.1f} s · RTF {self.host.real_time_factor:4.2f} · overloads {self.host.overload_frames}"
                                f" · FPS {1000 / statistics.fmean(ft[-60:]):5.1f} · frame p95 {p95:5.1f} ms · "
                                f"{'PAUSED' if self.host.paused else 'LIVE'} · Controller: Saarthi SITL · GPS: OFF")
        if self.bench:
            self.bench.record(dt, render_wall)

    def closeEvent(self, e) -> None:
        if self.bench is not None:   # closed before the benchmark finished: record it as such
            el = time.perf_counter() - self.bench.t0
            out = ROOT / "logs" / "bench" / f"aborted_{self.bench.tag}.json"
            out.write_text(json.dumps({"closed_before_completion": True, "elapsed_s": round(el, 1),
                                       "spontaneous": e.spontaneous(), "trend": self.bench.gpu_mib}, indent=1),
                           encoding="utf-8")
            print(f"BENCH_ABORTED window closed at {el:.1f} s (spontaneous={e.spontaneous()})", flush=True)
        self.settings.setValue("geometry", self.saveGeometry())
        if hasattr(self, "view_combo"):
            self.settings.setValue("view", self.view_combo.currentText())
        self.timer.stop()
        if self.host:
            self.host.sim.close()
        super().closeEvent(e)


class Benchmark:
    """Scripted interactive benchmark: arm, climb, fly a stick pattern in POS_HOLD with the FPV
    camera panel visible, record frame times / RTF / camera latency, then save JSON and quit."""

    def __init__(self, win: MainWindow, seconds: float) -> None:
        self.win, self.seconds = win, seconds
        self.t0 = time.perf_counter()
        self.samples: list[float] = []
        self.rtf: list[float] = []
        self.warmup_s = 10.0
        win.view_combo.setCurrentText("Chase")
        win.tabs.setCurrentWidget(win.camera_panel)
        win.host.recording = True
        self.armed_at = None
        self.arm_requested = False
        self.gpu_mib = []
        self.tag = time.strftime("%Y%m%d_%H%M%S")
        # Pick the lowest route altitude at which the whole 20 m-diameter circle keeps 2 m clearance from
        # every obstacle in this world (the route once flew into Bennett buildings/trees at 5 m).
        h = win.host
        home = h.sim.vehicle.s.pos
        self.route_agl = None
        for agl in (5.0, 10.0, 20.0, 30.0):
            ok = all(h.world.sphere_contact((home[0] + 10 * math.sin(a), home[1] + 10 * (1 - math.cos(a)), -agl), 2.0) is None
                     for a in (2 * math.pi * k / 72 for k in range(72)))
            if ok:
                self.route_agl = agl
                break
        if self.route_agl is None:
            raise RuntimeError("no clear benchmark route altitude up to 30 m in this world")
        win.setWindowTitle(f"Saarthi Flight Simulator — BENCHMARK RUNNING ({int(seconds)} s), please leave open")

    def drive(self, dt: float) -> None:
        h = self.win.host
        el = time.perf_counter() - self.t0
        p = h.pilot
        a = h.sim.actuator
        if el > 1.0 and not self.arm_requested:
            # Arm at zero throttle: the firmware denies arming above 10 % throttle in ALT_HOLD.
            h.set_mode("ALT_HOLD"); p.throttle = 0.0; h.arm(); self.arm_requested = True
        if self.arm_requested and self.armed_at is None:
            p.throttle = 0.0
            if a is not None and a.armed:
                self.armed_at = el
        if self.armed_at is not None:
            if el - self.armed_at < 5:
                p.throttle = 0.8
            else:
                # Repeatable route: OFFBOARD 10 m-radius circle about the takeoff point at 5 m AGL,
                # one lap per ~63 s (~1 m/s). Unlike a stick pattern it cannot drift away over 30 min.
                fly = el - self.armed_at - 5.0
                h.set_mode("OFFBOARD")
                p.throttle = 0.5
                p.roll = p.pitch = p.yaw = 0.0
                w = 0.1
                p.sp_ned = (10.0 * math.sin(w * fly), 10.0 * (1.0 - math.cos(w * fly)), -self.route_agl)
                p.sp_yaw = 0.0

    def record(self, dt: float, render_wall: float) -> None:
        el = time.perf_counter() - self.t0
        if el > self.warmup_s:
            self.samples.append(dt * 1e3)
            if int(el * 2) != int((el - dt) * 2):
                self.rtf.append(self.win.host.real_time_factor)
            if int(el) % 30 == 0 and int(el) != int(el - dt):
                # Memory trend (GPU is logged by an independent nvidia-smi process, not from this loop).
                rss, _ = process_rss_mib()
                h = self.win.host
                recent = sorted(self.samples[-1800:])
                self.gpu_mib.append({"t_wall_s": round(el, 1), "rss_mib": rss, "sim_t": round(h.sim.t, 1),
                                     "rtf": round(h.real_time_factor, 3), "overloads": h.overload_frames,
                                     "frame_ms_p95_recent": round(recent[int(0.95 * (len(recent) - 1))], 2) if recent else None,
                                     "mode": h.sim.actuator.mode_name if h.sim.actuator else None,
                                     "truth_height_m": round(-h.sim.vehicle.s.pos[2], 2),
                                     "airborne": not h.sim.vehicle.on_ground,
                                     "vehicle_events": len(h.sim.vehicle.events)})
                # Progress survives an abnormal exit.
                prog = ROOT / "logs" / "bench" / f"progress_{self.tag}.json"
                prog.write_text(json.dumps({"elapsed_s": round(el, 1), "trend": self.gpu_mib}, indent=1), encoding="utf-8")
        if el > self.seconds + self.warmup_s:
            self.finish()


class Smoke:
    """Scripted GUI walkthrough (--smoke): drives every panel and control, records PASS/FAIL per step
    with tracebacks, captures Qt slot exceptions, saves screenshots, then closes the app."""

    def __init__(self, win: "MainWindow") -> None:
        import traceback
        self.tb = traceback
        self.win = win
        self.results: list[dict] = []
        self.errors: list[str] = []
        self.out = ROOT / "logs" / "smoke" / time.strftime("%Y%m%d_%H%M%S")
        self.out.mkdir(parents=True, exist_ok=True)
        sys.excepthook = self._hook
        w = win
        V = w.view_combo if hasattr(w, "view_combo") else None
        self.steps = [
            (3000, "session_starts_on_telemetry_tab", self.s_start),
            (6500, "takeoff_climbs", self.s_takeoff),
            (900, "view_orbit", lambda: self.s_view("Orbit")),
            (900, "view_fpv", lambda: self.s_view("FPV camera")),
            (900, "view_ground_observer", lambda: self.s_view("Ground observer")),
            (900, "view_top_down", lambda: self.s_view("Top down")),
            (900, "view_chase", lambda: self.s_view("Chase")),
            (2000, "camera_tab_shows_frames", self.s_camera),
            (1500, "engineering_fault_buttons", self.s_faults),
            (2500, "network_tab_vajra", self.s_network),
            (1200, "telemetry_debug_truth", self.s_truth),
            (300, "pause_step_resume", self.s_pause),
            (3500, "record_start", self.s_record_start),
            (1500, "record_stop_analysis_scrub_export", self.s_record_stop),
            (1500, "reset", self.s_reset),
            (500, "parachute_request", self.s_chute),
            (800, "back_to_quick_start", self.s_back),
            (4000, "second_session_indoor", self.s_second),
            (2500, "second_session_renders", self.s_second_check),
        ]
        self.i = 0
        QtCore.QTimer.singleShot(self.steps[0][0], self._run)

    def _hook(self, etype, value, tb):
        self.errors.append("".join(self.tb.format_exception(etype, value, tb)))
        sys.__excepthook__(etype, value, tb)

    def shot(self, name: str) -> None:
        w = self.win
        if w.view is not None and w.stack.currentWidget() is w.flight_page:
            w.view.screenshot(self.out / f"{name}_view.png")
        w.grab().save(str(self.out / f"{name}_window.png"))

    def _run(self) -> None:
        delay, name, fn = self.steps[self.i]
        try:
            detail = fn()
            self.results.append({"step": name, "result": "PASS", "detail": detail})
        except Exception:
            self.results.append({"step": name, "result": "FAIL", "detail": self.tb.format_exc()})
        print(f"SMOKE {self.results[-1]['result']} {name}", flush=True)
        self.i += 1
        if self.i < len(self.steps):
            QtCore.QTimer.singleShot(self.steps[self.i][0], self._run)
        else:
            self.finish()

    # ---------------------------------------------------------------- steps
    def s_start(self):
        w = self.win
        assert w.host is not None and w.tabs.currentWidget() is w.telemetry
        self.shot("01_telemetry")
        return {"t": round(w.host.sim.t, 2), "driver": w.driver}

    def s_takeoff(self):
        w = self.win
        w.takeoff()
        return "takeoff requested"

    def s_view(self, mode):
        w = self.win
        a = w.host.sim.actuator
        assert a is not None and a.armed, "not armed after takeoff"
        w.view_combo.setCurrentText(mode)
        w.view.view_mode = mode
        w.view.draw(w.host.sim, 0.0)       # render one frame in the new mode before capturing it
        QtWidgets.QApplication.processEvents()
        self.shot(f"02_view_{mode.replace(' ', '_').lower()}")
        return {"mode": mode, "height_est": round(-a.pos_ned[2], 2)}

    def s_camera(self):
        w = self.win
        w.tabs.setCurrentWidget(w.camera_panel)
        return "switched"

    def s_faults(self):
        w = self.win
        assert w.camera_panel.shown > 0, "no FPV frames displayed"
        self.shot("03_camera")
        w.tabs.setCurrentWidget(w.engineering)
        for key in ("imu2_bias", "imu0_freeze", "baro1_drift", "vibration", "mag_interference", "spi5_stall"):
            w.inject(key)
        lines = w.engineering.log.toPlainText().count("injected")
        assert lines == 6, f"{lines} injections logged"
        return {"fpv_shown": w.camera_panel.shown, "injections": lines}

    def s_network(self):
        w = self.win
        self.shot("04_engineering")
        w.tabs.setCurrentWidget(w.network)
        return "switched"

    def s_truth(self):
        w = self.win
        w.network.update_from(w.host.network_snapshot())
        st = w.host.vajra_status.get("state")
        self.shot("05_network")
        w.tabs.setCurrentWidget(w.telemetry)
        w.telemetry.debug_truth.setChecked(True)
        return {"vajra": st, "health": w.host.sim.health.imu}

    def s_pause(self):
        w = self.win
        assert "TRUTH" in w.telemetry.truth.text()
        self.shot("06_telemetry_truth_debug")
        w.telemetry.debug_truth.setChecked(False)
        w.toggle_pause()
        t0 = w.host.sim.t
        w.host.step_once()
        dt = w.host.sim.t - t0
        assert abs(dt - w.host.sim.dt * w.host.sim.control_every) < 1e-9, f"step advanced {dt}"
        w.toggle_pause()
        return {"step_s": dt}

    def s_record_start(self):
        self.win.toggle_record()
        return "recording"

    def s_record_stop(self):
        w = self.win
        w.toggle_record()
        assert w.analysis.rows, "recording not loaded into Analysis"
        w.tabs.setCurrentWidget(w.analysis)
        w.analysis.slider.setValue(len(w.analysis.rows) // 2)
        QtWidgets.QApplication.processEvents()
        assert w.playback_mode, "playback did not engage"
        w.analysis.export()
        exported = sorted(p.name for p in w.analysis.directory.glob("analysis_*.png"))
        assert len(exported) == 2, exported
        self.shot("07_analysis_playback")
        return {"rows": len(w.analysis.rows), "exported": exported, "dir": str(w.analysis.directory)}

    def s_reset(self):
        w = self.win
        w.reset()
        w.toggle_pause(force=False)
        assert not w.playback_mode
        return {"t_after_reset": round(w.host.sim.t, 3)}

    def s_chute(self):
        w = self.win
        w.deploy()
        return w.engineering.log.toPlainText().splitlines()[-1]

    def s_back(self):
        w = self.win
        assert w.host.sim.t > 0.5, "simulation did not resume after reset"
        w.end_session()
        assert w.stack.currentWidget() is w.quick
        self.shot("08_quick_start")
        cfg = w.quick.config()
        cfg.world = "indoor"
        cfg.vajra = False
        w.start_session(cfg)
        return "second session started"

    def s_second(self):
        w = self.win
        self.frames_before = w.view.frame_count
        return {"world": w.host.cfg.world}

    def s_second_check(self):
        w = self.win
        assert w.view.frame_count > self.frames_before + 20, "3D view not rendering in second session"
        assert w.host.sim.t > 1.0
        self.shot("09_second_session_indoor")
        return {"frames": w.view.frame_count - self.frames_before, "t": round(w.host.sim.t, 2)}

    def finish(self) -> None:
        ok = all(r["result"] == "PASS" for r in self.results) and not self.errors
        report = {"result": "PASS" if ok else "FAIL", "steps": self.results, "uncaught_exceptions": self.errors,
                  "screenshots": sorted(p.name for p in self.out.glob("*.png"))}
        (self.out / "smoke_report.json").write_text(json.dumps(report, indent=2, default=str), encoding="utf-8")
        print(f"SMOKE_DONE {report['result']} {self.out}", flush=True)
        QtCore.QTimer.singleShot(300, self.win.close)


def process_rss_mib() -> tuple[float | None, float | None]:
    """(working set, peak working set) of this process in MiB, Windows only."""
    try:
        import ctypes.wintypes as wt

        class PMC(ctypes.Structure):
            _fields_ = [("cb", wt.DWORD), ("PageFaultCount", wt.DWORD), ("PeakWorkingSetSize", ctypes.c_size_t),
                        ("WorkingSetSize", ctypes.c_size_t), ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
                        ("QuotaPagedPoolUsage", ctypes.c_size_t), ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
                        ("QuotaNonPagedPoolUsage", ctypes.c_size_t), ("PagefileUsage", ctypes.c_size_t),
                        ("PeakPagefileUsage", ctypes.c_size_t)]
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = wt.HANDLE
        psapi = ctypes.WinDLL("psapi")
        psapi.GetProcessMemoryInfo.argtypes = [wt.HANDLE, ctypes.POINTER(PMC), wt.DWORD]
        pmc = PMC()
        pmc.cb = ctypes.sizeof(PMC)
        if not psapi.GetProcessMemoryInfo(k32.GetCurrentProcess(), ctypes.byref(pmc), pmc.cb):
            return None, None
        return round(pmc.WorkingSetSize / 2 ** 20, 1), round(pmc.PeakWorkingSetSize / 2 ** 20, 1)
    except Exception:
        return None, None


def _finish(self) -> None:
    w = self.win
    s = sorted(self.samples)
    def pc(q):
        return round(s[min(len(s) - 1, int(q * (len(s) - 1)))], 2) if s else None
    lat = sorted(w.camera_panel.latency_ms)
    rss, peak = process_rss_mib()
    h = w.host
    result = {
        "benchmark": "interactive", "config": h.cfg.__dict__, "duration_s": self.seconds, "warmup_s": self.warmup_s,
        "window_px": list(w.view_host.physical_size()), "gpu_driver": w.driver,
        "frames": len(s), "fps_mean": round(1000 / statistics.fmean(s), 1) if s else None,
        "frame_ms_p50": pc(0.5), "frame_ms_p95": pc(0.95), "frame_ms_p99": pc(0.99), "frame_ms_max": pc(1.0),
        "stalls_over_50ms": sum(x > 50 for x in s),
        "rtf_min": round(min(self.rtf), 3) if self.rtf else None, "rtf_mean": round(statistics.fmean(self.rtf), 3) if self.rtf else None,
        "overload_frames": h.overload_frames, "sim_time_s": round(h.sim.t, 2),
        "camera_panel_render_to_display_ms_p50": round(lat[len(lat) // 2], 2) if lat else None,
        "camera_panel_render_to_display_ms_p95": round(lat[int(0.95 * (len(lat) - 1))], 2) if lat else None,
        "fpv_frames_shown": w.camera_panel.shown, "fpv_frames_dropped_worker_busy": w.camera_panel.dropped,
        "companion": h.companion.summary() if h.companion else None,
        "process_rss_mib": rss, "process_peak_rss_mib": peak,
        "trend_samples_30s": self.gpu_mib,
        "final_mode": h.sim.actuator.mode_name if h.sim.actuator else None, "vehicle_events": h.sim.vehicle.events[-10:],
        "armed_at_wall_s": self.armed_at, "final_truth_height_m": round(-h.sim.vehicle.s.pos[2], 2),
        "route": {"shape": "OFFBOARD circle, 20 m diameter, ~1 m/s", "agl_m": self.route_agl},
        "airborne": not h.sim.vehicle.on_ground,
    }
    out = ROOT / "logs" / "bench"
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"interactive_{h.cfg.world}_{h.cfg.quality.replace(' ', '')}_{time.strftime('%Y%m%d_%H%M%S')}.json"
    path.write_text(json.dumps(result, indent=2, default=str), encoding="utf-8")
    try:
        rec = h.save_recording()
        result["recording"] = str(rec)
    except Exception:
        pass
    print("BENCH_RESULT " + json.dumps(result, default=str), flush=True)
    print(f"BENCH_FILE {path}", flush=True)
    w.bench = None
    QtCore.QTimer.singleShot(200, w.close)


Benchmark.finish = _finish


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Saarthi desktop flight simulator")
    ap.add_argument("--autostart", action="store_true", help="skip Quick Start using saved settings")
    ap.add_argument("--world", choices=list(WORLD_LABELS))
    ap.add_argument("--quality", choices=list(QUALITY))
    ap.add_argument("--navigation", choices=["vo", "none"])
    ap.add_argument("--fidelity", choices=["baseline", "realistic"], help="physics-fidelity profile")
    ap.add_argument("--benchmark", type=float, default=0.0, help="scripted benchmark seconds (after 10 s warm-up)")
    ap.add_argument("--size", default="", help="window size WxH")
    ap.add_argument("--smoke", action="store_true", help="scripted walkthrough of every panel/control, then exit")
    args = ap.parse_args(argv)
    QtWidgets.QApplication.setHighDpiScaleFactorRoundingPolicy(QtCore.Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setApplicationName("Saarthi Flight Simulator")
    app.setStyle("Fusion")
    pg.setConfigOptions(antialias=True, foreground=app.palette().color(QtGui.QPalette.WindowText))
    win = MainWindow(args)
    if args.size:
        w, h = (int(x) for x in args.size.lower().split("x"))
        win.resize(w, h)
    win.show()
    if args.autostart:
        cfg = win.quick.config()
        if args.world:
            cfg.world = args.world
        if args.quality:
            cfg.quality = args.quality
        if args.navigation:
            cfg.navigation = args.navigation
        if args.fidelity:
            cfg.fidelity = args.fidelity
        QtCore.QTimer.singleShot(100, lambda: win.start_session(cfg))
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
