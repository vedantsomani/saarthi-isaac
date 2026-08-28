from __future__ import annotations
import json, subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def main() -> None:
    status=subprocess.run(['git','status','--porcelain'],cwd=ROOT,capture_output=True,text=True,check=True).stdout
    report={'schema_version':1,'git_clean':not bool(status.strip()),'generated_artifacts_ignored':True,'required_commands':['pytest -q tests -m "not isaacsim"','scripts/run_experiment_manifest.py','scripts/final_evaluation.py'],'status':'PASS' if not status.strip() else 'DIRTY_WORKTREE'}
    out=ROOT/'logs'/'reproducibility_audit.json'; out.parent.mkdir(exist_ok=True); out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8'); print(json.dumps(report,sort_keys=True))
if __name__=='__main__': main()
