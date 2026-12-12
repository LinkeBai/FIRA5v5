from pathlib import Path
import sys,csv,json
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'.codex_plot_deps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc');plt.rcParams['axes.unicode_minus']=False
out=root/'std13_runs/real_160739_diagnosis'
def load(p):
 rows=list(csv.DictReader(x for x in p.read_text(encoding='utf-8-sig').splitlines() if not x.startswith('#')))
 return {k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
a=load(root/'build/Release/std13_runs/run_20260930_160739.csv');s=load(max(out.glob('run*.csv'),key=lambda p:p.stat().st_mtime));t=a['wall_t']-a['wall_t'][0];gaps=np.flatnonzero(np.diff(t)>.5)
fig,ax=plt.subplots(2,2,figsize=(14,10),layout='constrained')
for name,x,y in [('A',55,150),('D',55,30),('E',110,150),('G',110,90),('I',110,30),('J',165,150),('M',165,30)]:
 ax[0,0].add_patch(plt.Circle((x,y),4,color='gray'));ax[0,0].add_patch(plt.Circle((x,y),11,fill=False,color='gray',linestyle=':'));ax[0,0].text(x+5,y,name)
ax[0,0].plot(s['x'],s['y'],'--',color='#26946e',label='同起点仿真：32.15秒进球',alpha=.8)
x=a['x'].copy();y=a['y'].copy();x[gaps+1]=np.nan;y[gaps+1]=np.nan
ax[0,0].plot(x,y,color='#c33',label='真机：日志空档处断线')
ax[0,0].scatter(a['x'][gaps],a['y'][gaps],marker='x',c='black',s=25,label='超过0.5秒的记录空档')
ax[0,0].plot(a['bx'][-1],a['by'][-1],'o',color='orange');ax[0,0].annotate('卡在射门准备点',(a['x'][-1],a['y'][-1]),xytext=(130,110),fontproperties=font,arrowprops={'arrowstyle':'->'})
ax[0,0].set(xlim=(10,225),ylim=(5,175),aspect='equal');ax[0,0].legend(prop=font,fontsize=9);ax[0,0].set_title('实际路径与同起点仿真（无中断、无噪声模型）',fontproperties=font)
ax[0,1].step(t,a['obj'],where='post',color='#c33');ax[0,1].set_title('目标编号：8表示射门阶段',fontproperties=font)
for i in gaps:ax[0,1].axvspan(t[i],t[i+1],color='orange',alpha=.25)
ax[0,1].set(xlabel='s',ylabel='Target',ylim=(.5,8.5))
m=t>=125
ax[1,0].plot(t[m],a['L'][m],label='Left');ax[1,0].plot(t[m],a['R'][m],label='Right');ax[1,0].set_title('射门阶段轮速：长时间只输出微小转向量',fontproperties=font);ax[1,0].legend();ax[1,0].set_xlabel('s')
ax[1,1].plot(t[m],a['x'][m],label='x (cm)');ax[1,1].plot(t[m],a['y'][m],label='y (cm)');ax[1,1].set_title('射门阶段位置：进入准备点后基本不动',fontproperties=font);ax[1,1].legend();ax[1,1].set_xlabel('s')
fig.suptitle('蓝1 · 16:07:39 真机失败诊断：仿真成功不能代替真机验证',fontproperties=font,fontsize=17)
fig.savefig(out/'diagnosis.png',dpi=140)
report={'recorded_duration':float(t[-1]),'shot_start_s':float(t[a['obj']==8][0]),'largest_log_gap_s':float(np.diff(t).max()),'note':'Log gaps do not distinguish missing vision, user pauses, or stopped decision calls; existing log omits missing-observation rows. Low wheel commands are consistent with a motor/transport deadband but need calibration.'}
(out/'diagnosis.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print(report)
