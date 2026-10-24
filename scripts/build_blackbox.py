"""Build with a detected desktop C compiler; outputs stay under ignored build/."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
def build(test=False):
    target=ROOT/"blackbox/build";target.mkdir(parents=True,exist_ok=True)
    compiler=os.environ.get("BLACKBOX_CC") or ("C:/msys64/ucrt64/bin/gcc.exe" if Path("C:/msys64/ucrt64/bin/gcc.exe").exists() else shutil.which("cc"))
    if not compiler: raise RuntimeError("Set BLACKBOX_CC to a GCC/Clang C11 compiler")
    env=os.environ.copy();env["PATH"]=str(Path(compiler).parent)+os.pathsep+env.get("PATH","")
    common=[compiler,"-std=c11","-O2","-Wall","-Wextra","-Wpedantic","-Werror","-I",str(ROOT/"blackbox/include")]
    core=[str(ROOT/"blackbox/src"/name) for name in ("blackbox.c","blackbox_crc.c","blackbox_trigger.c","blackbox_serialization.c")]
    library=target/("blackbox.dll" if sys.platform=="win32" else "libblackbox.dylib" if sys.platform=="darwin" else "libblackbox.so")
    subprocess.run(common+["-shared","-fPIC"]+core+[str(ROOT/"blackbox/bridge/blackbox_bridge.c"),"-o",str(library),"-lm"],env=env,check=True)
    for name in ("test_blackbox","benchmark_blackbox"):
        executable=target/(name+(".exe" if sys.platform=="win32" else ""))
        subprocess.run(common+core+[str(ROOT/f"blackbox/tests/{name}.c"),"-o",str(executable),"-lm"],env=env,check=True)
        if test:
            result=subprocess.run([str(executable)],env=env,check=True,capture_output=True,text=True)
            print(result.stdout,end="")
            (target/f"{name}_results.txt").write_text(result.stdout)
    return library
if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("--test",action="store_true")
    build(parser.parse_args().test)
