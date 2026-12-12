from pathlib import Path
import sys,csv,json
root=Path.cwd();sys.path.insert(0,str(root/'.codex_plot_deps'))
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
sources=[root.parent/'FIRA5V5_1425归位原版_20261004/std13_runs/run_20261004_214706.csv',root.parent/'FIRA5V5_1425原射门_PD开关_20261005/std13_runs/run_20261005_111902.csv']
out=root/'std13_runs/compare_20261005_111902';out.mkdir(exist_ok=True)
fig,axes=plt.subplots(1,2,figsize=(12,6),layout='constrained')
report=[]
for ax,p,title in zip(axes,sources,['昨天21:47 原程序','今天11:19 PD开关版（关闭）']):
 lines=p.read_text(encoding='utf-8-sig').splitlines();rows=list(csv.DictReader(l for l in lines if not l.startswith('#')))
 order=[tuple(map(float,t.split(':'))) for t in next(l for l in lines if l.startswith('# order')).split()[2:]]
 for n,(cx,cy,d) in enumerate(order[1:8],1):
  rr=[r for r in rows if int(r['obj'])==n];ax.plot([float(r['x']) for r in rr],[float(r['y']) for r in rr],color=plt.cm.tab10(n-1));ax.scatter(cx,cy,c='gray',s=20);ax.text(cx+2,cy+2,str(n));ax.add_patch(plt.Circle((cx,cy),10,fill=False,color='gray',ls=':',alpha=.5))
 rr=[r for r in rows if int(r['obj'])==8];ax.plot([float(r['x']) for r in rr],[float(r['y']) for r in rr],'k');ax.scatter(float(rows[0]['bx']),float(rows[0]['by']),c='orange',s=80,label='初始球位');ax.plot([220,220],[70,110],c='green',lw=3);ax.set(xlim=(20,225),ylim=(0,180));ax.set_aspect('equal');ax.grid(alpha=.2);ax.set_title(title,fontproperties=font);ax.legend(prop=font)
 report.append({'path':str(p),'header':lines[0],'order':order,'duration':rows[-1]['t'],'ball_start':[rows[0]['bx'],rows[0]['by']],'ball_end':[rows[-1]['bx'],rows[-1]['by']]})
fig.savefig(out/'comparison.png',dpi=140);(out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8');print(json.dumps(report,ensure_ascii=False))
p=root.parent/'FIRA5V5_1425原射门_PD开关_20261005/vision_audit/20261005_031902_013Z/events.jsonl';events=[json.loads(l) for l in p.read_text(encoding='utf8').splitlines()];vs=[e for e in events if e['event']=='vision'];print('visionframes',len(vs),'missingrobot4',sum(not any(r['robot']==4 for r in e['robots']) for e in vs));print('ball variation',min(e['ball']['x'] for e in vs),max(e['ball']['x'] for e in vs))
