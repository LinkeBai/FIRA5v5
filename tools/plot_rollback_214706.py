from pathlib import Path
import csv, sys, re, json
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'.codex_plot_deps'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
out=root/'std13_runs/rollback_214706'
out.mkdir(exist_ok=True)
fig,axes=plt.subplots(1,2,squeeze=False,figsize=(13,5),layout='constrained')
report=[]
for i,stamp in enumerate(['214706']):
    path=root.parent/f'FIRA5V5_1425归位原版_20261004/std13_runs/run_20261004_{stamp}.csv'
    lines=path.read_text(encoding='utf-8-sig').splitlines()
    rows=list(csv.DictReader(l for l in lines if not l.startswith('#')))
    a={k:np.array([float(r[k]) for r in rows]) for k in rows[0]}
    order=[tuple(map(float,s.split(':'))) for s in next(l for l in lines if l.startswith('# order')).split()[2:]]
    phases=[]
    for n in range(1,9):
        m=a['obj']==n
        if not m.any(): continue
        x,y=a['x'][m],a['y'][m]
        p={'stage':n,'start':round(float(a['t'][m][0]),3),'end':round(float(a['t'][m][-1]),3)}
        if n<=7:
            cx,cy,d=order[n]
            r=np.hypot(x-cx,y-cy)
            near=r<=18
            angles=np.unwrap(np.arctan2(y-cy,x-cx))
            p.update(min_radius=round(float(r.min()),2),near_radius_median=round(float(np.median(r[near])),2) if near.any() else None,angle_net_deg=round(float((angles[-1]-angles[0])*180/np.pi),1))
        phases.append(p)
    dt=np.diff(a['t']); ds=np.hypot(np.diff(a['x']),np.diff(a['y']))
    item={'file':path.name,'header':lines[:2],'duration':float(a['t'][-1]),'phases':phases,'gaps_over_100ms':int((dt>.1).sum()),'max_gap':float(dt.max()),'max_position_step':float(ds.max()),'ball_start':[float(a['bx'][0]),float(a['by'][0])],'ball_end':[float(a['bx'][-1]),float(a['by'][-1])],'ball_max_displacement':float(np.hypot(a['bx']-a['bx'][0],a['by']-a['by'][0]).max())}
    item['gaps']=[{'t':float(a['t'][k+1]),'stage':int(a['obj'][k+1]),'duration':round(float(dt[k]),3)} for k in np.flatnonzero(dt>.1)]
    moved=np.flatnonzero(np.hypot(a['bx']-a['bx'][0],a['by']-a['by'][0])>3)
    goal=np.flatnonzero((a['bx']>=219)&(a['by']>=70)&(a['by']<=110))
    item['first_ball_move_gt3cm']=float(a['t'][moved[0]]) if len(moved) else None
    item['first_goal_mouth']=float(a['t'][goal[0]]) if len(goal) else None
    report.append(item)
    for j,ax in enumerate(axes[i]):
        for n,(cx,cy,d) in enumerate(order[1:8],1):
            ax.scatter(cx,cy,c='gray',s=30)
            ax.add_patch(plt.Circle((cx,cy),10,fill=False,ls=':',color='#bbbbbb'))
            ax.text(cx+2,cy+2,str(n),clip_on=True)
        for n in range(1,9):
            m=a['obj']==n
            ax.plot(a['x'][m],a['y'][m],lw=1.3,label=f'阶段{n}',color=plt.cm.tab10((n-1)%10))
        ax.plot(a['bx'],a['by'],'--',color='black',lw=1,label='球路')
        ax.scatter(a['x'][0],a['y'][0],marker='s',c='black',label='起点')
        ax.scatter(a['x'][-1],a['y'][-1],marker='x',c='red',label='记录终点')
        ax.plot([220,220],[70,110],c='green',lw=4,label='球门口')
        ax.set_aspect('equal'); ax.grid(alpha=.2)
        ax.set(xlim=(20,225) if j==0 else (115,225),ylim=(0,180) if j==0 else (45,115),xlabel='x (cm)',ylabel='y (cm)')
        ax.set_title(f'{stamp[:2]}:{stamp[2:4]}:{stamp[4:]} '+('整场轨迹' if j==0 else '射门区域'),fontproperties=font)
    axes[i,0].legend(prop=font,ncol=4,fontsize=8,loc='upper center',bbox_to_anchor=(0.5,-0.10))
fig.suptitle('21:47:06 实测：14:25归位原程序\n数字表示绕障顺序；灰色10cm圆为参考，黑色虚线为视觉记录球路',fontproperties=font)
fig.savefig(out/'trajectories.png',dpi=150)
(out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=False,indent=2))




