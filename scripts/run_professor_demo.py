"""Deterministic text-mode professor demo manifest."""
from __future__ import annotations
import argparse, json
from pathlib import Path
def main() -> None:
    p=argparse.ArgumentParser(); p.add_argument('--output', type=Path, default=Path('logs/professor_demo/summary.json')); a=p.parse_args()
    summary={'schema_version':1,'demo':'PRAHARI','deterministic':True,'single_drone':True,'story':['DISARMED','MANUAL','HOLD','AUTO','RTL','LAND'],'visualizer':'text-mode fallback'}
    a.output.parent.mkdir(parents=True, exist_ok=True); a.output.write_text(json.dumps(summary, indent=2)+'\n', encoding='utf-8'); print(json.dumps(summary, sort_keys=True))
if __name__ == '__main__': main()
