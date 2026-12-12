from pathlib import Path
import json,sys,csv
root=Path.cwd();sys.path.insert(0,str(root/'.codex_plot_deps'))
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image,ImageDraw
p=root/'build/Release/vision_audit/20261004_133707_836Z';out=root/'std13_runs/audit_213707';out.mkdir(exist_ok=True)
e=[json.loads(x) for x in (p/'events.jsonl').read_text(encoding='utf-8-sig').splitlines()];v=[x for x in e if x['event']=='vision'];c={x['vision_monotonic_s']:x for x in e if x['event']=='control'}
a=[]
for x in v:
 r=next((r for r in x['robots'] if r['robot']==2),None)
 if r:a.append((x,r))
sp=[]
for (pv,pr),(nv,nr) in zip(a,a[1:]):
 dt=(nv['capture_utc_ms']-pv['capture_utc_ms'])/1000;d=np.hypot(nr['x']-pr['x'],nr['y']-pr['y']);dh=abs(np.remainder(nr['theta']-pr['theta']+np.pi,2*np.pi)-np.pi)
 sp.append({'frame':nv['frame'],'t':(nv['capture_utc_ms']-v[0]['capture_utc_ms'])/1000,'d':float(d),'dt':dt,'dh':float(dh),'old':pv['frame'],'stage':c.get(nv['vision_monotonic_s'],{}).get('circled')})
print('frames',len(v),'missing',len(v)-len(a),'images',len(list((p/'frames').glob('*.jpg'))),'duration',(v[-1]['capture_utc_ms']-v[0]['capture_utc_ms'])/1000)
print('top displacement',json.dumps(sorted(sp,key=lambda x:x['d'],reverse=True)[:8]));print('top heading',json.dumps(sorted(sp,key=lambda x:x['dh'],reverse=True)[:8]))
# Actual circle distance minima per recorded stage.
rows=list(csv.DictReader(x for x in (root/'build/Release/std13_runs/run_20261004_213707.csv').read_text(encoding='utf-8-sig').splitlines() if not x.startswith('#')))
order=[(55,150),(110,150),(165,150),(110,90),(55,30),(110,30),(165,30)]
fig,ax=plt.subplots(figsize=(9,7))
for i,(cx,cy) in enumerate(order,1):
 rr=[r for r in rows if int(r['obj'])==i];xx=np.array([float(r['x']) for r in rr]);yy=np.array([float(r['y']) for r in rr]);dd=np.hypot(xx-cx,yy-cy);k=int(np.argmin(dd));print('stage',i,'start',rr[0]['t'],'end',rr[-1]['t'],'min',dd[k],'frame',rr[k]['frame']);ax.plot(xx,yy,label=str(i));ax.add_patch(plt.Circle((cx,cy),10,fill=False,color='gray',ls=':'));ax.text(cx,cy,str(i))
rr=[r for r in rows if int(r['obj'])==8];ax.plot([float(r['x']) for r in rr],[float(r['y']) for r in rr],color='black',label='shot');ax.plot([float(r['bx']) for r in rows],[float(r['by']) for r in rows],'k--',alpha=.5);ax.set(xlim=(20,225),ylim=(0,180));ax.set_aspect('equal');ax.legend();ax.grid();fig.savefig(out/'trajectory.png',dpi=130)
# Inspect actual pictures surrounding largest jumps and closest approach frames via nearest timestamp.
chosen=set()
for s in sorted(sp,key=lambda x:x['d'],reverse=True)[:4]+sorted(sp,key=lambda x:x['dh'],reverse=True)[:4]:
 for n in [s['old'],s['frame']]:
  q=min([z for z in v if 'image' in z],key=lambda z:abs(z['frame']-n));chosen.add(q['frame'])
canvas=Image.new('RGB',(960,300*((len(chosen)+1)//2)),'white');draw=ImageDraw.Draw(canvas)
for i,n in enumerate(sorted(chosen)):
 z=next(z for z in v if z['frame']==n);im=Image.open(p/z['image']);im.thumbnail((480,270));x=i%2*480;y=i//2*300;canvas.paste(im,(x,y+25));draw.text((x+5,y+5),f'frame {n} t={(z["capture_utc_ms"]-v[0]["capture_utc_ms"])/1000:.3f}s',fill='black')
canvas.save(out/'frames.jpg')
(out/'spikes.json').write_text(json.dumps(sp,indent=2))
print('ball end',rows[-1]['bx'],rows[-1]['by'])



