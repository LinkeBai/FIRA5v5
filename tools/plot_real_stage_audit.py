from pathlib import Path
import sys, csv
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / '.codex_plot_deps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font = FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
source = root / 'build/Release/std13_runs/run_20261004_165009.csv'
rows = list(csv.DictReader(l for l in source.read_text(encoding='utf-8-sig').splitlines() if not l.startswith('#')))
a = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
out = root / 'std13_runs/trajectory_audit_20261004'
out.mkdir(exist_ok=True)
fig, axes = plt.subplots(1, 2, figsize=(13, 5.5), layout='constrained')
points = {'B':(55,120),'C':(55,60),'E':(110,150),'G':(110,90),'I':(110,30),'K':(165,120),'L':(165,60)}
for ax in axes:
    for label, (x,y) in points.items():
        ax.add_patch(plt.Circle((x,y),4,color='#aaaaaa'))
        ax.add_patch(plt.Circle((x,y),12,fill=False,linestyle=':',color='#bbbbbb'))
        ax.text(x+5,y,label,clip_on=True)
    for mask,color,label in [(a['obj']<7,'#3269af','前六障碍'),(a['obj']==7,'#2a985f','最后一障碍'),(a['obj']==8,'#d04b38','射门接近')]:
        ax.plot(a['x'][mask],a['y'][mask],color=color,label=label,lw=1.5)
    ax.scatter(a['bx'][0],a['by'][0],s=80,c='#e7b120',edgecolor='black',label='球的初始位置')
    ax.scatter(a['x'][-1],a['y'][-1],s=65,marker='x',c='#d04b38',label='记录终点')
    ax.set_aspect('equal');ax.grid(alpha=.2);ax.set_xlabel('x (cm)');ax.set_ylabel('y (cm)')
axes[0].set(xlim=(20,225),ylim=(0,180));axes[1].set(xlim=(130,200),ylim=(45,175))
axes[0].legend(prop=font,fontsize=9)
axes[0].set_title('整场记录轨迹',fontproperties=font)
axes[1].set_title('末圈与射门阶段放大',fontproperties=font)
fig.suptitle('16:50 真机记录：已关闭平滑，删除末圈避障前的版本\n蓝线是日志轨迹；灰色12cm圆仅作几何参考，不是原版实测轨迹',fontproperties=font,fontsize=12)
fig.savefig(out / 'real_165009_stages.png',dpi=145)
