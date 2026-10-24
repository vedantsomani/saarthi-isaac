"""Validate BBX1, report CRC errors, export samples and event CSVs."""
import argparse
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from saarthi.blackbox.decoder import decode,export_csv,report
def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("file",type=Path);parser.add_argument("--csv",type=Path)
    args=parser.parse_args()
    try: recording=decode(args.file)
    except (ValueError,OSError) as error: parser.exit(2,f"Invalid blackbox: {error}\n")
    print(report(recording));export_csv(recording,args.csv or args.file.with_suffix(".csv"))
    return 1 if recording.corrupt_samples or recording.corrupt_events else 0
if __name__=="__main__": raise SystemExit(main())
