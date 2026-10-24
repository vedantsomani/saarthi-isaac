"""Build, run C tests/benchmark, then all pure project tests without launching Kit."""
import os
from pathlib import Path
import subprocess
import sys
from build_blackbox import build
ROOT=Path(__file__).resolve().parents[1]
if __name__=="__main__":
    build(test=True)
    env=os.environ.copy();env["PYTHONPATH"]=str(ROOT/"src")
    result=subprocess.run([sys.executable,"-m","pytest","-q","-p","no:cacheprovider","tests","-m","not isaacsim"],cwd=ROOT,env=env)
    raise SystemExit(result.returncode)
