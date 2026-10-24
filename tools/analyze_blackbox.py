import argparse
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from saarthi.blackbox.analysis import analyze
if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("file",type=Path);parser.add_argument("--output",type=Path)
    args=parser.parse_args()
    for path in analyze(args.file,args.output): print(path)
