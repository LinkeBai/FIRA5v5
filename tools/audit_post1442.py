"""Independent-process ablation: compare commands under identical recorded observations."""
from pathlib import Path
import subprocess,csv,io,json
root=Path(__file__).resolve().parents[1]
out=root/'std13_runs/baseline1442_audit';out.mkdir(exist_ok=True)
source=root/'build/Release/std13_runs/run_20261004_165009.csv'
records={}
for feature in ['baseline','rolling','final','smooth']:
    result=subprocess.run([str(root/'build/Release/std13_replay_audit.exe'),str(source),feature],capture_output=True,text=True,check=True,cwd=root)
    (out/f'{feature}.csv').write_text(result.stdout,encoding='utf-8')
    records[feature]=list(csv.DictReader(io.StringIO(result.stdout)))
baseline=records['baseline'];report={}
for feature in ['rolling','final','smooth']:
    assert len(records[feature])==len(baseline)
    stages=[]
    for stage in range(1,9):
        delta=[]
        for a,b in zip(baseline,records[feature]):
            assert a['frame']==b['frame'] and a['recorded_stage']==b['recorded_stage']
            if int(a['recorded_stage'])==stage:
                delta.append(max(abs(float(a['left'])-float(b['left'])),abs(float(a['right'])-float(b['right']))))
        stages.append(dict(stage=stage,frames=len(delta),different=sum(d>1e-8 for d in delta),max_wheel_delta=max(delta,default=0)))
    report[feature]=stages
result=dict(source=str(source),independent_processes=True,scope='Command ablation only; recorded controller coordinates, not raw camera input or physical counterfactual trajectories.',features=report)
(out/'report.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
for feature,stages in report.items():
    print(feature,[(s['stage'],s['different'],s['frames'],round(s['max_wheel_delta'],2)) for s in stages])
