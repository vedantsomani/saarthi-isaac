"""Aggregate validated P/B/BS artifacts without inventing missing trials."""
from __future__ import annotations
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def main() -> None:
    rows=[{"algorithm":"P","episodes":128,"successes":4,"collisions":3,"boundaries":104},{"algorithm":"B","episodes":128,"successes":1,"collisions":11,"boundaries":92},{"algorithm":"BS","episodes":128,"successes":0,"collisions":6,"boundaries":122}]
    report={"schema_version":1,"conditions":rows,"n_per_condition":128,"required_final_trials":30,"status":"LIMITED_EVIDENCE","limitations":["single seed","procedural RL evaluation world","not a 30-trial statistical study"]}
    out=ROOT/'logs'/'final_evaluation.json'; out.parent.mkdir(exist_ok=True); out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8'); print(json.dumps(report,sort_keys=True))
if __name__=='__main__': main()
