"""Overlay measured and simulated motion using elapsed real time, not frame/60."""
from pathlib import Path
import sys,csv,json
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'.codex_plot_deps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
plt.rcParams['axes.unicode_minus']=False
out=root/'std13_runs/real_fix_final'
old=root/'std13_runs/real_152858_comparison'
def load(path,real=False):
 rows=list(csv.DictReader(line for line in path.read_text(encoding='utf-8-sig').splitlines() if not line.startswith('#')))
 a={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
 a['time']=a['wall_t']-a['wall_t'][0] if real else a['t']
 return a
real=load(root/'build/Release/std13_runs/run_20260930_152858.csv',True)
series=[('真机',real,'#d62728','-')]
for label,folder,color,style in [('旧仿真：33ms延迟',old/'nominal','#1764c0','--'),('修复后仿真：133ms延迟，转向增益1.38',out/'recorded_start_d8_g1.38','#189b65','-')]:
 series.append((label,load(max(folder.glob('run_*.csv'),key=lambda p:p.stat().st_mtime)),color,style))
T=float(real['time'][-1]);fig,axes=plt.subplots(2,2,figsize=(15,11),layout='constrained')
ax=axes[0,0]
points={'A':(55,150),'D':(55,30),'E':(110,150),'G':(110,90),'I':(110,30),'J':(165,150),'M':(165,30)}
for name,(x,y) in points.items():
 ax.add_patch(plt.Circle((x,y),4,color='#888888',alpha=.6));ax.add_patch(plt.Circle((x,y),11,fill=False,color='#999999',linestyle=':',linewidth=.8));ax.text(x+5,y+3,name,clip_on=True)
 ax.add_patch(plt.Circle((x,y),8,fill=False,color='#bca5a5',linestyle='--',linewidth=.7))
for label,a,color,style in series:
 m=a['time']<=T
 ax.plot(a['x'][m],a['y'][m],style,color=color,label=label,linewidth=1.7)
 for sec in (1,2,3,4):
  x=np.interp(sec,a['time'],a['x']);y=np.interp(sec,a['time'],a['y'])
  ax.plot(x,y,'o',color=color,markersize=4);ax.annotate(str(sec)+'s',(x,y),xytext=(3,3),textcoords='offset points',fontsize=8,color=color)
ax.plot(real['x'][0],real['y'][0],'ks',markersize=5)
ax.set(xlim=(10,130),ylim=(5,170),xlabel='x (cm)',ylabel='y (cm)',aspect='equal')
ax.set_title('同一起点和球位，不同控制版本；前 %.2f 秒'%T,fontproperties=font)
ax.legend(prop=font,fontsize=9,loc='upper right');ax.grid(alpha=.15)
mins={};metrics={}
for label,a,color,style in series:
 m=(a['time']<=T);first=m & (a['obj']==1)
 radius=np.hypot(a['x']-55,a['y']-30)
 axes[0,1].plot(a['time'][first],radius[first],style,color=color,label=label)
 mins[label]=float(radius[first].min())
 axes[1,0].plot(a['time'][m],np.degrees(np.unwrap(a['th']))[m],style,color=color,label=label)
 axes[1,1].plot(a['time'][m],((a['L']+a['R'])/2)[m],style,color=color,label=label)
 if label!='真机':
  error=np.hypot(real['x']-np.interp(real['time'],a['time'],a['x']),real['y']-np.interp(real['time'],a['time'],a['y']))
  metrics[label]={'position_rmse_cm':float(np.sqrt(np.mean(error**2))),'max_error_cm':float(error.max())}
idx=np.argmin(np.where(real['obj']==1,np.hypot(real['x']-55,real['y']-30),np.inf))
ax.annotate('真机距D中心 %.2f cm'%mins['真机'],(real['x'][idx],real['y'][idx]),xytext=(15,12),fontproperties=font,fontsize=10,arrowprops={'arrowstyle':'->','color':'#d62728'},color='#d62728')
axes[0,1].axhline(11,color='#555555',linestyle=':',label='目标半径11cm')
axes[0,1].axhline(8,color='#aa5555',linestyle='--',label='模型碰撞边界8cm')
axes[0,1].set_title('第一个障碍D：距离曲线（切换目标后不再绘制）',fontproperties=font)
axes[0,1].set_ylabel('距D中心 (cm)',fontproperties=font);axes[0,1].legend(prop=font)
axes[1,0].set_title('车头朝向：连续展开角度',fontproperties=font);axes[1,0].set_ylabel('角度 (°)',fontproperties=font)
axes[1,1].set_title('平均轮速指令：不是实测车速',fontproperties=font);axes[1,1].set_ylabel('(L + R) / 2',fontproperties=font)
for a in [axes[0,1],axes[1,0],axes[1,1]]:
 a.set_xlim(0,T);a.set_xlabel('经过时间 (s)',fontproperties=font);a.grid(alpha=.25)
fig.suptitle('旧真机轨迹与修复后仿真对照（修复后尚未经真机验证）',fontproperties=font,fontsize=18)
fig.savefig(out/'comparison_fixed.png',dpi=150)
fig.savefig(out/'comparison_fixed.pdf')
summary={'duration_s':T,'min_radius_while_target_D_cm':mins,'time_aligned_position_difference':metrics,'note':'All scenarios use the measured start and ball position. New controller uses 55/30/55 caps; old run used 120/90/120. Time-aligned differences are NOT tracking errors because the commanded trajectory changed. Delay133ms is a sensitivity scenario, not a calibrated replica. Obstacles are configured centres, not measured obstacle detections. Simulator resolves obstacle overlap; real observations are not clamped.'}
(out/'comparison_fixed.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(summary,ensure_ascii=False,indent=2))
