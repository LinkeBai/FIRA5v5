from pathlib import Path
import sys,csv
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'.codex_plot_deps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc');plt.rcParams['axes.unicode_minus']=False
out=root/'std13_runs/real_162438_diagnosis'
r=list(csv.DictReader(x for x in (out/'snapshot.csv').read_text().splitlines() if not x.startswith('#')));r=[x for x in r if x.get('wall_t') and x['obj']=='8']
a={k:np.array([float(x[k]) for x in r]) for k in r[0]};t=a['wall_t']-a['wall_t'][0]
fig,ax=plt.subplots(2,2,figsize=(13,9),layout='constrained')
ax[0,0].plot(a['x'],a['y'],color='#c33',label='真机射门阶段路径');ax[0,0].plot(a['bx'][-1],a['by'][-1],'o',color='orange',label='球未移动');ax[0,0].plot([a['x'][-1],220],[a['y'][-1],76.5],'--',color='gray',label='目标门角方向');ax[0,0].plot([220,220],[70,110],color='green');ax[0,0].set(xlim=(140,225),ylim=(65,165),aspect='equal');ax[0,0].legend(prop=font);ax[0,0].set_title('七障碍完成后卡在球后',fontproperties=font)
m=t>t[-1]-5
raw=a['th'][m];mean=np.array([np.arctan2(np.sin(raw[max(0,i-6):i+1]).mean(),np.cos(raw[max(0,i-6):i+1]).mean()) for i in range(len(raw))]);target=np.arctan2(76.5-a['by'][m],220-a['bx'][m])
ax[0,1].plot(t[m],raw*180/np.pi,label='原始视觉朝向',alpha=.55);ax[0,1].plot(t[m],mean*180/np.pi,label='7帧角度均值（离线演示）');ax[0,1].plot(t[m],target*180/np.pi,'--',label='目标角度');ax[0,1].legend(prop=font);ax[0,1].set_title('最后5秒：朝向跳动使连续达标困难',fontproperties=font)
ax[1,0].plot(t[m],a['L'][m],label='Left');ax[1,0].plot(t[m],a['R'][m],label='Right');ax[1,0].legend();ax[1,0].set_title('原版指令：微调与零速反复切换，没有冲球',fontproperties=font)
ax[1,1].plot(t,np.hypot(a['x']-a['bx'],a['y']-a['by']));ax[1,1].set_title('距球距离：长时间维持约22cm',fontproperties=font);ax[1,1].set_ylabel('cm')
for q in ax.flat:q.grid(alpha=.2)
for q in [ax[0,1],ax[1,0],ax[1,1]]:q.set_xlabel('seconds since shooting phase')
fig.suptitle('16:24:38真机日志 · 射门卡住诊断（修正版尚未真机验证）',fontproperties=font,fontsize=16)
fig.savefig(out/'shooting.png',dpi=140)
