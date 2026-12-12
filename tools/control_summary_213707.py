from pathlib import Path
import json,collections
p=Path('build/Release/vision_audit/20261004_133707_836Z/events.jsonl');e=[json.loads(s) for s in p.read_text(encoding='utf8').splitlines()];v=[x for x in e if x['event']=='vision'];c=[x for x in e if x['event']=='control'];t0=v[0]['capture_utc_ms']
def t(x):return round((x['capture_utc_ms']-t0)/1000,3)
print('REASONS',collections.Counter(x['control_reason'] for x in c))
print('ESCAPE intervals')
for x in c:
 if x['control_reason']=='circle_escape': print(t(x),x['control_detail'].get('object_before'),round(x['control_detail']['distance_cm'],2),round(x['control_detail'].get('target_heading_rad',0),3))
print('REVERSE CHANGES')
last=None;count=collections.Counter()
for x in c:
 d=x['control_detail']
 if 'reverse_selected' not in d:continue
 cur=(d['object_before'],d['reverse_selected']);
 if last and cur[0]==last[0] and cur[1]!=last[1]:
  count[cur[0]]+=1;print(t(x),cur,x['control_reason'],'dist',round(d['distance_cm'],2),'target',round(d['target_heading_rad'],3),'heading',round(d['robot_heading_rad'],3),'err',round(d['heading_error_wrapped_rad'],3))
 last=cur
print('reverse counts',dict(count))
print('SHOT segments')
last=None
for x in c:
 if x['shooting']:
  if x['control_reason']!=last:
   print(t(x),x['control_reason'],{k:round(val,3) for k,val in x['control_detail'].items() if k in ['shot_lateral','shot_along','shot_heading_error','shot_projected_goal_y','centre_ray_goal_y','corner_wait_frames','corner_stable_frames','pd_inplace_turn','pd_relative_theta']});last=x['control_reason']

