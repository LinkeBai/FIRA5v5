"""Compare old and corner shooting in identical physics, retaining all failures."""
from pathlib import Path
import os,subprocess,csv,json,sys
repo=Path(__file__).resolve().parents[1]
root=repo/'std13_runs/smooth_links_20261004'
if '--baseline' in sys.argv:root=root/'baseline_final'
if '--reverse' in sys.argv:root=root/'reverse_final'
root.mkdir(parents=True,exist_ok=True)
base={k:v for k,v in os.environ.items() if not k.startswith('STD13_')}
if '--baseline' in sys.argv:base['STD13_BASELINE_TRANSITIONS']='1'
if '--reverse' in sys.argv:base['STD13_LAST_REVERSE']='1'
summary=[]
for half in [0,1]:
    for delay,gain,noise in [(2,1,0),(8,1.38,0),(8,1.38,.015)]:
        pair={}
        for label,exe in [('rolling','std13_sim')]:
            folder=root/f'{label}_h{half}_d{delay}_n{noise}';folder.mkdir(parents=True,exist_ok=True)
            env=dict(base,STD13_BIG_RADIUS='1',STD13_DELAY_FRAMES=str(delay),STD13_TURN_GAIN=str(gain),STD13_HEADING_NOISE=str(noise),STD13_CASE_REPORT=str(folder/'cases.csv'))
            run=subprocess.run([str(repo/f'build/Release/{exe}.exe'),'30','12',str(half)],env=env,capture_output=True,cwd=repo)
            (folder/'summary.txt').write_bytes(run.stdout+run.stderr)
            if run.returncode not in (0,1):raise RuntimeError(f'{exe}: exit {run.returncode}')
            rows=list(csv.DictReader((folder/'cases.csv').open()))
            assert len(rows)==30
            pair[label]={k:sum(int(x[k]) for x in rows) for k in ['goal','corner','early','hits']}
            pair[label]['collision_free_runs']=sum(int(x['hits'])==0 for x in rows)
            pair[label]['strict_suite_exit']=run.returncode
        summary.append(dict(half=half,delay=delay,gain=gain,noise_rad=noise,**pair))
for label,exe in [('rolling','std13_sim')]:
    folder=root/f'{label}_demo';folder.mkdir(exist_ok=True)
    env=dict(base,STD13_BIG_RADIUS='1',STD13_POINTS='BCEGIKL',STD13_LOG=str(folder),STD13_CASE_REPORT=str(folder/'cases.csv'))
    run=subprocess.run([str(repo/f'build/Release/{exe}.exe'),'1','12','0'],env=env,capture_output=True,cwd=repo)
    (folder/'summary.txt').write_bytes(run.stdout+run.stderr)
(root/'final_comparison.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary),flush=True)
