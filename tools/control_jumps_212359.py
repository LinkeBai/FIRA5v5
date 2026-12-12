exec(open('tools/control_summary_212359.py',encoding='utf-8-sig').read().split("print('REASONS'")[0])
import math
pairs=[]
for a,b in zip(c,c[1:]):
 da,db=a['control_detail'],b['control_detail']
 if 'target_heading_rad' in da and 'target_heading_rad' in db and da.get('object_before')==db.get('object_before'):
  delta=abs(math.remainder(db['target_heading_rad']-da['target_heading_rad'],2*math.pi));pairs.append((delta,a,b))
for delta,a,b in sorted(pairs,key=lambda z:z[0],reverse=True)[:6]:
 print('jump',round(delta*180/math.pi,1),t(a),t(b),a['control_reason'],b['control_reason'],'dist',round(a['control_detail']['distance_cm'],2),round(b['control_detail']['distance_cm'],2),'heading change',round(math.remainder(b['control_detail']['robot_heading_rad']-a['control_detail']['robot_heading_rad'],2*math.pi)*180/math.pi,1))
print('reverse',[(x['control_detail'].get('object_before'),x['control_reason']) for x in c if False])
print('shot first',next(t(x) for x in c if x['shooting']))
print('cancels beforecommit',sum(x['control_reason']=='shot_alignment_cancel' and t(x)<28.315 for x in c))
print('after shots mins',min(x['control_detail'].get('distance_cm',999) for x in c))
