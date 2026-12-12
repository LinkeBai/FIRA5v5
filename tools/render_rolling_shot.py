from pathlib import Path
import csv,sys,math,json
repo=Path(__file__).resolve().parents[1];sys.path.insert(0,str(repo/'.codex_plot_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='C:/Windows/Fonts/msyh.ttc');plt.rcParams['font.family']=font.get_name();plt.rcParams['axes.unicode_minus']=False
root=repo/'std13_runs/rolling_shot_20261004'
def latest(folder):return max(folder.glob('run_*.csv'),key=lambda p:p.stat().st_mtime)
def read(p):return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(l for l in p.read_text(encoding='utf-8-sig').splitlines() if not l.startswith('#'))]
real=read(root/'run_20261004_111350.csv');new=read(latest(root/'BEFGHIM_final'))
oldshot=[r for r in read(latest(repo/'std13_runs/corner_shot_20261004/corner_demo')) if r['obj']>=8]
shot=[r for r in read(latest(root/'rolling_demo')) if r['obj']>=8]
fig,axes=plt.subplots(1,3,figsize=(14,5.8))
for ax,rows,title in zip(axes[:2],[real,new],['真机日志：旧表现（BEFGHIM）','修改后仿真：第一圈（BEFGHIM）']):
 rows=[r for r in rows if r['obj']==1]
 ax.plot([r['x'] for r in rows],[r['y'] for r in rows],color='#1769aa',lw=2)
 backward=[r for r in rows if r['L']+r['R']<-.2];ax.scatter([r['x'] for r in backward],[r['y'] for r in backward],s=9,color='#d64545',label='主动倒车指令')
 for r in rows[::25]:ax.arrow(r['x'],r['y'],3*math.cos(r['th']),3*math.sin(r['th']),width=.15,color='#444444',head_width=1.3,length_includes_head=True)
 ax.add_patch(plt.Circle((55,120),4,color='#777777'));ax.add_patch(plt.Circle((55,120),12,fill=False,ls=':',color='#777777'))
 ax.set_title(title);ax.set(xlim=(28,80),ylim=(82,146));ax.set_aspect('equal');ax.legend(fontsize=8,loc='lower right');ax.grid(alpha=.2)
ax=axes[2]
for rows,color,label in [(oldshot,'#de8f2b','修改前仿真'),(shot,'#1769aa','修改后仿真')]:ax.plot([r['x'] for r in rows],[r['y'] for r in rows],color=color,lw=2,label=label)
ax.plot([r['bx'] for r in shot],[r['by'] for r in shot],color='#259744',lw=2,label='修改后球路')
fire=next(r for r in shot if r['L']>=69 and r['R']>=69)
ax.scatter([fire['x']],[fire['y']],color='#ad277c',s=45,zorder=5,label='途中全速冲球')
ax.annotate('距球 %.1f cm 即冲球'%math.hypot(fire['x']-fire['bx'],fire['y']-fire['by']),(fire['x'],fire['y']),xytext=(145,110),arrowprops={'arrowstyle':'->'},fontsize=9)
ax.add_patch(plt.Rectangle((211,86),8,8,color='#777777',label='中间门将'));ax.plot([220,220],[70,110],color='black');ax.set_title('射门轨迹对照（ADEGIJM，仿真）');ax.set(xlim=(140,228),ylim=(28,118));ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=8,loc='lower right')
for ax in axes:ax.set_xlabel('x / cm');ax.set_ylabel('y / cm')
fig.suptitle('黑色箭头为车头朝向；真机与仿真起始状态不同，不能当作标定后的误差测量',fontsize=11)
fig.tight_layout();fig.savefig(root/'trajectory_comparison.png',dpi=160)
def metrics(rows):return {'shooting_seconds':len(rows)/60,'no_translation_seconds':sum(abs(r['L']+r['R'])<1 for r in rows)/60}
report={'old_ADEGIJM':metrics(oldshot),'new_ADEGIJM':metrics(shot),'release_distance_cm':math.hypot(fire['x']-fire['bx'],fire['y']-fire['by']),'new_BE​FGHIM_reverse_frames':sum(r['L']+r['R']<-.2 for r in new if r['obj']<8)}
(root/'demo_metrics.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print(json.dumps(report))
