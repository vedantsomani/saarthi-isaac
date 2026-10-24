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
CORE = [FIRMWARE / "src" / name for name in ("fcw.c", "fc.c")]
SUFFIX = ".exe" if sys.platform == "win32" else ""
LIBRARY = FIRMWARE / "build" / ("fc.dll" if sys.platform == "win32" else "libfc.dylib" if sys.platform == "darwin" else "libfc.so")


def compiler() -> str:
    found = os.environ.get("FIRMWARE_CC") or os.environ.get("BLACKBOX_CC")
    if not found and Path("C:/msys64/ucrt64/bin/gcc.exe").exists():
        found = "C:/msys64/ucrt64/bin/gcc.exe"
    found = found or shutil.which("cc") or shutil.which("gcc")
    if not found:
        raise RuntimeError("Set FIRMWARE_CC to a GCC/Clang C11 compiler")
    return found


def build(test: bool = False) -> Path:
    cc = compiler()
    target = FIRMWARE / "build"
    target.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    common = [cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
              "-Wdouble-promotion", "-Wno-error=double-promotion", "-I", str(FIRMWARE / "include")]
    core = [str(path) for path in CORE]
    subprocess.run(common + ["-shared", "-fPIC"] + core + ["-o", str(LIBRARY), "-lm"], env=env, check=True)
    network = ["-lws2_32"] if sys.platform == "win32" else []
    subprocess.run(common + core + [str(FIRMWARE / "sitl" / "fc_sitl.c"), "-o", str(target / f"fc_sitl{SUFFIX}"), "-lm"] + network,
                   env=env, check=True)
    tests = target / f"test_fc{SUFFIX}"
    subprocess.run(common + core + [str(FIRMWARE / "tests" / "test_fc.c"), "-o", str(tests), "-lm"], env=env, check=True)
    if test:
        result = subprocess.run([str(tests)], env=env, capture_output=True, text=True)
        print(result.stdout, end="")
        (target / "test_fc_results.txt").write_text(result.stdout, encoding="utf-8")
        if result.returncode:
            raise SystemExit(result.returncode)
    return LIBRARY


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--test", action="store_true", help="run the C unit tests after building")
    build(parser.parse_args().test)
