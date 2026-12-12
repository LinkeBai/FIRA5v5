from pathlib import Path
import json,statistics,collections
p=Path('build/Release/vision_audit/20261004_133707_836Z/events.jsonl');c=[json.loads(x) for x in p.read_text(encoding='utf8').splitlines() if '"event":"control"' in x];c=[x for x in c if x['control_reason']=='shot_rotate_align'];a=c[-200:]
for key in ['shot_heading_error','shot_projected_goal_y','shot_lateral','corner_stable_frames']:
 z=[x['control_detail'][key] for x in a if key in x['control_detail']];print(key,min(z),max(z))
print('cornerallowed',sum(x['control_detail'].get('shot_corner_allowed',0) for x in a),'of',len(a));print('error signchanges',sum(a[i]['control_detail']['shot_heading_error']*a[i-1]['control_detail']['shot_heading_error']<0 for i in range(1,len(a))))
