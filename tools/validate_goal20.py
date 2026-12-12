"""Reproduce all 3432 nominal cases; no hardware or GUI is launched."""
import csv, hashlib, itertools, json, os, subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
os.chdir(root)
folder=root/'std13_runs/goal20_final';folder.mkdir(exist_ok=True)
subprocess.run(['cmake','--build','build','--config','Release','--target','std13_sim','-j','4'],check=True)
env={k:v for k,v in os.environ.items() if not k.startswith('STD13_')}
env.update(STD13_SPEED_LINE='120',STD13_SPEED_CIRCLE='90',STD13_SPEED_SHOOT='120',STD13_REQUIRE_20S='1')
expected={''.join(v) for v in itertools.combinations('ABCDEFGHIJKLM',7)}
summary={}
for half,label in [(0,'left'),(1,'right')]:
    env['STD13_CASE_REPORT']=str(folder/(label+'.csv'))
    with (folder/(label+'.txt')).open('wb') as out:
        result=subprocess.run(['build/Release/std13_sim.exe','1716','11',str(half),'1'],env=env,stdout=out)
    rows=list(csv.DictReader((folder/(label+'.csv')).open()))
    assert len(rows)==1716 and {r['points'] for r in rows}==expected
    assert result.returncode==0
    for r in rows:
        assert all(r[k]=='1' for k in ['goal','stopped','corner','strict20'])
        assert r['hits']=='0' and r['early']=='0' and r['circled']=='7' and r['visited']=='7'
        assert 0<float(r['time_s'])<=20
    summary[label]={'cases':len(rows),'mean_s':sum(float(r['time_s']) for r in rows)/len(rows),'worst':max(rows,key=lambda r:float(r['time_s']))}
env['STD13_POINTS']=summary['left']['worst']['points'];env['STD13_LOG']=str(folder)
env['STD13_CASE_REPORT']=str(folder/'worst_case.csv')
with (folder/'worst_case.txt').open('wb') as out:
    subprocess.run(['build/Release/std13_sim.exe','1','11','0'],env=env,stdout=out,check=True)
summary['settings']={'radius_cm':11,'line':120,'circle':90,'shoot':120,'delay_frames':2,'dt_s':1/60}
paths=['src/std13/legacy/DecisionMakingx.cpp','src/std13/legacy/DecisionMakingx.h','src/std13/Std13Runner.cpp','tests/std13_sim/std13_sim.cpp','build/Release/std13_sim.exe']
summary['sha256']={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in paths}
(folder/'validation.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
subprocess.run(['python','tools/render_goal20.py'],check=True)
print(json.dumps(summary,indent=2))
