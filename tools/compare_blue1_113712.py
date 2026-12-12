from pathlib import Path
import csv,json,sys,math
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'.codex_plot_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
out=root/'std13_runs/compare_blue1_113712';out.mkdir(exist_ok=True)
fig,axs=plt.subplots(1,2,figsize=(13,6),layout='constrained')
report=[]
for ax,stamp,robot,title in zip(axs,['113247','113712'],[4,1],['蓝4 11:32','蓝1 11:37']):
 p=root/f'build/Release/std13_runs/run_20261005_{stamp}.csv'
 lines=p.read_text(encoding='utf-8-sig').splitlines()
 rows=list(csv.DictReader(l for l in lines if not l.startswith('#')))
 order=[tuple(map(float,x.split(':'))) for x in next(l for l in lines if l.startswith('# order')).split()[2:]]
 stages=[]
 for i,(cx,cy,direction) in enumerate(order[1:8],1):
  rr=[r for r in rows if int(r['obj'])==i and r['seen']=='1']
  if not rr:continue
  ds=[math.hypot(float(r['x'])-cx,float(r['y'])-cy) for r in rr]
  flips=sum(float(a['L'])*float(b['L'])<0 or float(a['R'])*float(b['R'])<0 for a,b in zip(rr,rr[1:]))
  stages.append(dict(stage=i,center=[cx,cy],direction=direction,duration=round(float(rr[-1]['t'])-float(rr[0]['t']),3),min_radius=round(min(ds),2),max_radius=round(max(ds),2),wheel_sign_flips=flips))
  ax.plot([float(r['x']) for r in rr],[float(r['y']) for r in rr],color=plt.cm.tab10(i-1))
  ax.add_patch(plt.Circle((cx,cy),10,fill=False,color='gray',ls=':'))
  ax.text(cx+2,cy+2,str(i))
 shot=[r for r in rows if int(r['obj'])==8]
 ax.plot([float(r['x']) for r in shot],[float(r['y']) for r in shot],'k',lw=2)
 ax.plot([float(r['bx']) for r in rows],[float(r['by']) for r in rows],color='orange',ls='--')
 ax.scatter(float(rows[0]['x']),float(rows[0]['y']),c='green',s=40)
 ax.plot([220,220],[70,110],c='green',lw=4)
 ax.set(xlim=(20,225),ylim=(0,180));ax.set_aspect('equal');ax.grid(alpha=.2);ax.set_title(title,fontproperties=font)
 audit=root/(f'build/Release/vision_audit/20261005_03{stamp[2:]}_'+('931Z' if robot==4 else '435Z'))
 ev=[json.loads(l) for l in (audit/'events.jsonl').read_text(encoding='utf-8-sig').splitlines()]
 vs=[e for e in ev if e['event']=='vision']; samples=[]
 for e in vs:
  r=next((r for r in e['robots'] if r['robot']==robot),None)
  if r:samples.append((e,r))
 jumps=[]
 for (a,ar),(b,br) in zip(samples,samples[1:]):
  dt=(b['capture_utc_ms']-a['capture_utc_ms'])/1000
  jumps.append(dict(t=round((b['capture_utc_ms']-vs[0]['capture_utc_ms'])/1000,3),distance=math.hypot(br['x']-ar['x'],br['y']-ar['y']),heading_deg=abs(math.degrees(math.remainder(br['theta']-ar['theta'],2*math.pi))),dt=dt))
 item=dict(robot=robot,headers=[l for l in lines if l.startswith('#')],duration=float(rows[-1]['t']),start=[float(rows[0][k]) for k in ['x','y','th']],ball_start=[float(rows[0][k]) for k in ['bx','by']],ball_end=[float(rows[-1][k]) for k in ['bx','by']],shot_start=float(shot[0]['t']) if shot else None,stages=stages,vision_frames=len(vs),missing=len(vs)-len(samples),max_position_step=max(j['distance'] for j in jumps),max_heading_step=max(j['heading_deg'] for j in jumps),position_steps_over_3cm=sum(j['distance']>3 for j in jumps),heading_steps_over_30deg=sum(j['heading_deg']>30 for j in jumps),top_position_steps=sorted(jumps,key=lambda j:j['distance'],reverse=True)[:3])
 report.append(item)
fig.savefig(out/'comparison.png',dpi=150)
(out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(report,ensure_ascii=False,indent=2))
