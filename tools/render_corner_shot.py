from pathlib import Path
import csv,sys
repo=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(repo/'.codex_plot_deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=repo/'std13_runs/corner_shot_20261004'
fig,axes=plt.subplots(1,2,figsize=(11,6))
for ax,mode in zip(axes,['original','corner']):
    folder=root/f'{mode}_demo'
    source=folder/'reference.csv' if mode=='original' else next(folder.glob('run_*.csv'))
    rows=list(csv.DictReader(l for l in source.read_text(encoding='utf-8-sig').splitlines() if not l.startswith('#')))
    rows=[r for r in rows if int(r['obj'])>=8]
    ax.plot([float(r['x']) for r in rows],[float(r['y']) for r in rows],color='#1676b8',label='Robot')
    ax.plot([float(r['bx']) for r in rows],[float(r['by']) for r in rows],color='#ed8b17',lw=2,label='Ball')
    ax.add_patch(plt.Rectangle((211,86),8,8,color='gray',label='Central keeper'))
    for lo,hi in [(72.15,78),(102,107.85)]:
        ax.plot([222.15,222.15],[lo,hi],color='green',lw=6)
    ax.plot([220,220],[70,110],color='black',lw=1)
    if mode=='corner':ax.scatter([222.15],[104],marker='x',s=70,color='green',label='Locked target')
    report=list(csv.DictReader((folder/'cases.csv').open()))[0]
    outcome=f"goal in corner, {float(report['time_s']):.2f}s total" if int(report['goal']) else 'no goal within 90s'
    ax.set_title(('Original centre aim' if mode=='original' else 'Locked inner-corner shot')+'\n'+outcome)
    ax.set(xlim=(145,230),ylim=(0,180),xlabel='x (cm)',ylabel='y (cm)');ax.set_aspect('equal');ax.legend(fontsize=8,loc='lower left');ax.grid(alpha=.15)
fig.suptitle('ADEGIJM | shooting-stage paths | fixed 12cm mode | simulation')
fig.tight_layout();fig.savefig(root/'shooting_comparison.png',dpi=160)
print(root/'shooting_comparison.png')
