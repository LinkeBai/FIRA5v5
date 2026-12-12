from pathlib import Path
import re
old=Path('std13_runs/corner_shot_20261004/before_DecisionMakingx.cpp').read_text(encoding='utf-8-sig')
chunks=[]
for name in ['choosebestpt','CS_ToPositionNew','Vect_MidShoot1']:
 a=old.rindex('int CDecisionMakingx::'+name+'(');b=old.index('\n}',a)+2
 chunks.append(old[a:b])
inc='\n\n'.join(chunks)
for name in ['choosebestpt','CS_ToPositionNew','Vect_MidShoot1']:inc=re.sub(r'\b'+name+r'\b',name+'_1425',inc)
Path('src/std13/legacy/Original1425Shots.inc').write_text('// Exact bodies from the pre-corner-shot 14:25 snapshot, names renamed only.\n'+inc+'\n',encoding='utf8')
p=Path('src/std13/legacy/DecisionMakingx.cpp');s=p.read_text(encoding='utf8');s=s.replace('double& theta_e2 = m_positionError;','static double legacyPositionError=0;\n\tdouble& theta_e2 = m_isolatedPositionHistory ? m_positionError : legacyPositionError;',1)
a=s.rindex('int CDecisionMakingx::Vect_MidShoot1(');body=s.index('{',a);s=s[:body+1]+'\n    if(m_original1425Shot) return Vect_MidShoot1_1425(pRobotInford,ball,pSpeed);'+s[body+1:]
s+='\n#include "Original1425Shots.inc"\n';p.write_text(s,encoding='utf8')
