"""Build the flight core for the desktop: ctypes library, UDP SITL and C tests.

Outputs stay under the ignored firmware/build/. The same sources build for the
MCU; only firmware/sitl is desktop-specific.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware"
CORE = [FIRMWARE / "src" / name for name in ("fcw.c", "fcm.c", "fc.c")]
SUFFIX = ".exe" if sys.platform == "win32" else ""
LIBRARY = FIRMWARE / "build" / ("fc.dll" if sys.platform == "win32" else "libfc.dylib" if sys.platform == "darwin" else "libfc.so")


def compiler() -> str:
    found = os.environ.get("FIRMWARE_CC") or os.environ.get("BLACKBOX_CC")
    if not found and Path("C:/msys64/ucrt64/bin/gcc.exe").exists():
        found = "C:/msys64/ucrt64/bin/gcc.exe"
    found = found or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not found and Path("C:/Program Files/LLVM/bin/clang.exe").exists():
        found = "C:/Program Files/LLVM/bin/clang.exe"
    if not found:
        raise RuntimeError("Set FIRMWARE_CC to a GCC/Clang C11 compiler")
    return found


def _target_triple(cc: str) -> str:
    try:
        return subprocess.run([cc, "-dumpmachine"], capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return ""


def _public_functions() -> list[str]:
    import re
    names: list[str] = []
    for header in ("fc.h", "fcw.h", "fcm.h"):
        text = (FIRMWARE / "include" / header).read_text(encoding="utf-8")
        for match in re.finditer(r"^[A-Za-z_][\w \*]*?\b((?:fc|fcw|fcm)_\w+)\s*\([^;{]*\)\s*;", text, re.MULTILINE):
            if match.group(1) not in names:
                names.append(match.group(1))
    return names


def build(test: bool = False) -> Path:
    cc = compiler()
    target = FIRMWARE / "build"
    target.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    common = [cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
              "-Wdouble-promotion", "-Wno-error=double-promotion", "-I", str(FIRMWARE / "include")]
    core = [str(path) for path in CORE]
    msvc_target = sys.platform == "win32" and "msvc" in _target_triple(cc)
    libm = [] if msvc_target else ["-lm"]
    if msvc_target:
        # clang targeting MSVC has no -fPIC and exports nothing by default:
        # export every public function declared in the firmware headers.
        definition = target / "fc.def"
        definition.write_text("EXPORTS\n" + "\n".join(_public_functions()) + "\n", encoding="ascii")
        shared = ["-shared", f"-Wl,/DEF:{definition}"]
    else:
        shared = ["-shared", "-fPIC"]
    inputs = list(CORE) + list((FIRMWARE / "include").glob("*.h"))
    newest_input = max(p.stat().st_mtime for p in inputs)
    if not (LIBRARY.exists() and LIBRARY.stat().st_mtime >= newest_input):
        # Rebuild only when stale: Windows cannot overwrite a DLL that a running process (e.g. an
        # earlier test in the same pytest session) has loaded.
        subprocess.run(common + shared + core + ["-o", str(LIBRARY)] + libm, env=env, check=True)
    network = ["-lws2_32"] if sys.platform == "win32" else []
    subprocess.run(common + core + [str(FIRMWARE / "sitl" / "fc_sitl.c"), "-o", str(target / f"fc_sitl{SUFFIX}")] + libm + network,
                   env=env, check=True)
    tests = target / f"test_fc{SUFFIX}"
    subprocess.run(common + core + [str(FIRMWARE / "tests" / "test_fc.c"), "-o", str(tests)] + libm, env=env, check=True)
    frontend_tests = target / f"test_fcm{SUFFIX}"
    subprocess.run(common + core + [str(FIRMWARE / "tests" / "test_fcm.c"), "-o", str(frontend_tests)] + libm, env=env, check=True)
    if test:
        outputs = []
        for binary in (tests, frontend_tests):
            result = subprocess.run([str(binary)], env=env, capture_output=True, text=True)
            print(result.stdout, end="")
            outputs.append(result.stdout)
            if result.returncode:
                (target / "test_fc_results.txt").write_text("".join(outputs), encoding="utf-8")
                raise SystemExit(result.returncode)
        (target / "test_fc_results.txt").write_text("".join(outputs), encoding="utf-8")
    return LIBRARY


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--test", action="store_true", help="run the C unit tests after building")
    build(parser.parse_args().test)
