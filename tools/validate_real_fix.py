"""Regression suite for original-controller real-trajectory repairs (no radio IO)."""
import os,sys,csv,json,hashlib,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
out=root/'std13_runs/real_fix_final';out.mkdir(exist_ok=True)
exe=root/'build/Release/std13_sim.exe'
base={k:v for k,v in os.environ.items() if not k.startswith('STD13_')}
base.update(STD13_SPEED_LINE='55',STD13_SPEED_CIRCLE='30',STD13_SPEED_SHOOT='55')
results=[]
for half in [0,1]:
 for delay,gain in [(2,1),(8,1.38),(10,1.38)]:
  name=f'half{half}_delay{delay}_gain{gain}'
  e=base.copy();e.update(STD13_DELAY_FRAMES=str(delay),STD13_TURN_GAIN=str(gain),STD13_CASE_REPORT=str(out/(name+'.csv')))
  p=subprocess.run([str(exe),'1716','11',str(half),'1'],env=e,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
  (out/(name+'.txt')).write_bytes(p.stdout)
  rows=list(csv.DictReader((out/(name+'.csv')).open()))
  clean=sum(r['goal']=='1' and r['stopped']=='1' and r['visited']=='7' and r['circled']=='7' and r['early']=='0' and r['hits']=='0' and r['corner']=='1' for r in rows)
  times=[float(r['time_s']) for r in rows if r['goal']=='1']
  result=dict(name=name,returncode=p.returncode,total=len(rows),clean_corner=clean,mean_s=sum(times)/len(times),max_s=max(times))
  results.append(result);print(result,flush=True)
for delay,gain in [(2,1),(8,1),(8,1.38),(10,1.38)]:
 name=f'recorded_start_d{delay}_g{gain}';folder=out/name;folder.mkdir(exist_ok=True)
 e=base.copy();e.update(STD13_DELAY_FRAMES=str(delay),STD13_TURN_GAIN=str(gain),STD13_LOG=str(folder),STD13_CASE_REPORT=str(folder/'case.csv'),STD13_POINTS='ADEGIJM',STD13_START_X='27.41',STD13_START_Y='104.52',STD13_START_THETA='1.2793',STD13_BALL_X='183.16',STD13_BALL_Y='90.19')
 p=subprocess.run([str(exe),'1','11','0'],env=e,stdout=subprocess.PIPE,stderr=subprocess.STDOUT);(folder/'result.txt').write_bytes(p.stdout)
 result=dict(name=name,returncode=p.returncode,case=list(csv.DictReader((folder/'case.csv').open())));results.append(result);print(result,flush=True)
files=['src/std13/legacy/DecisionMakingx.cpp','src/std13/legacy/DecisionMakingx.h','src/std13/Std13Runner.cpp','tests/std13_sim/std13_sim.cpp','build/Release/std13_sim.exe']
report=dict(parameters=dict(radius=11,line=55,circle=30,shoot=55),results=results,sha256={s:hashlib.sha256((root/s).read_bytes()).hexdigest() for s in files},limits='Finite simulated scenarios only; not calibrated physical dynamics or a full-360 audit. Does not meet 20 seconds.')
(out/'validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
sys.exit(any(r['returncode']!=0 for r in results))
