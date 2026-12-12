from pathlib import Path
import csv,sys,json,math
repo=Path(__file__).resolve().parents[1];root=repo/'std13_runs/smooth_links_20261004';sys.path.insert(0,str(repo/'.codex_plot_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
plt.rcParams['font.family']=FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name();plt.rcParams['axes.unicode_minus']=False
def read(folder):
 p=max(folder.glob('run_*.csv'),key=lambda p:p.stat().st_mtime)
 return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(l for l in p.read_text().splitlines() if not l.startswith('#'))]
a=read(root/'baseline_reverseTrue');b=read(root/'reverse_final/rolling_demo')
fig,axs=plt.subplots(1,3,figsize=(14,5.4))
for ax,rows,title in zip(axs[:2],[a,b],['修改前：倒行结束后才准备正向射门','修改后：最后一圈提前准备正向出口']):
 for obj,color,label in [(7,'#326eb5','最后一圈'),(8,'#d88421','射门接近与冲球')]:
  s=[r for r in rows if r['obj']==obj];ax.plot([r['x'] for r in s],[r['y'] for r in s],color=color,label=label)
  for r in s[::20]:ax.arrow(r['x'],r['y'],3*math.cos(r['th']),3*math.sin(r['th']),width=.13,head_width=1,color=color)
 for x,y in [(165,120),(165,60)]:ax.add_patch(plt.Circle((x,y),4,color='gray'));ax.add_patch(plt.Circle((x,y),12,fill=False,ls=':',color='gray'))
 ax.plot([r['bx'] for r in rows if r['obj']==8],[r['by'] for r in rows if r['obj']==8],color='green',label='球路');ax.plot([220,220],[70,110],color='black');ax.set(title=title,xlim=(125,227),ylim=(30,145),xlabel='x / cm',ylabel='y / cm');ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=8)
metrics={}
for label,rows,color in [('before',a,'#d88421'),('after',b,'#326eb5')]:
 s=[r for r in rows if r['obj']==8];metrics[label]={'shooting_s':len(s)/60,'no_translation_s':sum(abs(r['L']+r['R'])<1 for r in s)/60}
 axs[2].plot([(r['frame']-s[0]['frame'])/60 for r in s],[(r['L']+r['R'])/2 for r in s],color=color,label='修改前' if label=='before' else '修改后')
axs[2].set(title='射门阶段平移指令',xlabel='进入射门阶段后的时间 / s',ylabel='平均轮速指令');axs[2].axhline(0,color='gray',lw=.5);axs[2].legend();axs[2].grid(alpha=.2)
fig.suptitle('BCEGIKL 仿真对照：人为将最后一圈入口车头反转180°；不是修改后的真机轨迹',fontsize=11);fig.tight_layout();fig.savefig(root/'transition_comparison.png',dpi=150)
(root/'final_demo_metrics.json').write_text(json.dumps(metrics,indent=2));print(json.dumps(metrics))
