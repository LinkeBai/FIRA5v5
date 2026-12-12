from pathlib import Path
import importlib.util, json, sys
import numpy as np
root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('calib',root/'tools/auto_calib/auto_calib.py')
c=importlib.util.module_from_spec(spec);spec.loader.exec_module(c)
out=root/'std13_runs/calib_failure_audit';out.mkdir(exist_ok=True)
b=c.imread_bgr(str(root/'calib_data/frame_auto_20261004_203130.png'))
m,t=c.build_white_mask(b)
def clusters(a,gap):
    result=[]
    for x in a:
        if result and x-result[-1][-1]<=gap:result[-1].append(int(x))
        else:result.append([int(x)])
    return [{'start':v[0],'end':v[-1],'mean':float(np.mean(v))} for v in result]
row=m.mean(1);col=m.mean(0)
report={'shape':b.shape,'row_clusters':clusters(np.flatnonzero(row>row.max()*.55),30),'col_clusters':clusters(np.flatnonzero(col>col.max()*.3),40),'traces':{}}
for x in [971,895]:
    r=c.trace_line(m,t,'v',lambda y:x,160,1040,halfwins=(30,8),pick='nearest',wmax=10)
    report['traces'][str(x)]=None if r is None else {k:float(r[k]) for k in ['cov','rms','n']}
c.imwrite(str(out/'white_mask.png'),m*255)
sys.path.insert(0,str(root/'.codex_plot_deps'))
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,ax=plt.subplots(figsize=(12,7))
ax.imshow(b[:,:,::-1]);ax.axvspan(941,1001,color='red',alpha=.25,label='Old center search: 971 +/-30px')
ax.axvline(895,color='lime',label='Visible center: about895px')
ax.legend();ax.set_title('Failed input frame: center line outside fixed search window')
fig.savefig(out/'center_window.png',dpi=130)
(out/'diagnosis.json').write_text(json.dumps(report,indent=2),encoding='utf8')
print(json.dumps(report,indent=2))
