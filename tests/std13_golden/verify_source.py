"""Assert that the port only has the reviewed portability/undefined-access fixes."""
from pathlib import Path
import hashlib,json
root=Path(__file__).parent
repo=root.parents[1]
def omit_shooting_functions(text):
    # Shooting is intentionally changed; every other function remains byte-for-byte
    # identical after the reviewed portability fixes. New shooting has separate tests.
    for name in ['choosebestpt','CS_ToPositionNew','Vect_MidShoot1']:
        start=text.rindex('int CDecisionMakingx::'+name+'(')
        end=text.index('\n}',start)+2
        text=text[:start]+'// APPROVED SHOT FUNCTION '+name+text[end:]
    return text
meta=json.loads((root/'reference/provenance.json').read_text(encoding='utf-8'))
for name,digest in meta['sha256'].items():
    data=(root/'reference'/name).read_bytes()
    assert hashlib.sha256(data).hexdigest()==digest,name
    expected=data.decode('gb18030').replace('\r\n','\n').replace('\r','')
    if name=='Globe.h':expected='#include "stdafx.h"\n'+expected
    if name=='DecisionMakingx.cpp':
        expected=expected.replace('static double theta_e2 = 0;\t\t//e2为上一周期角度误差','double& theta_e2 = m_positionError;\t\t//e2为上一周期角度误差')
        expected=expected.replace('\tm_shootSide = 0;','\tm_shootSide = 0;\n\tm_positionError = 0;')
        a=expected.index('\t//左右半场转换'); b=expected.index('\tROBOTAMOUNT = 5;',a)
        expected=expected[:a]+expected[a:b].replace('OpponentRobot[i + 1]','OpponentRobot[i]')+expected[b:]
        expected=expected.replace('double dx = oldBallPt[13].x - oldBallPt[0].x;','double dx = oldBallPtv[13].x - oldBallPtv[0].x;')
        expected=expected.replace('double dy = oldBallPt[13].y - oldBallPt[0].y;','double dy = oldBallPtv[13].y - oldBallPtv[0].y;')
        expected=expected.replace('CDecisionMakingx::CDecisionMakingx()\n{','CDecisionMakingx::CDecisionMakingx()\n{\n\trandomNo = FALSE; // Initialize toggles this flag; initialize before the first read.')
    actual=(repo/'src/std13/legacy'/name).read_text(encoding='utf-8')
    if name=='DecisionMakingx.cpp':
        actual=actual.replace('#include "Baseline1442Shots.inc"\n','')
        for line in ['\tm_transition = {};\n','\tm_releaseWindow = 0;\n','\tm_shotApproach = {};\n','\tm_cornerGoalY = 0;\n','\tm_cornerCommitted = false;\n','\tm_cornerHeading = 0;\n','\tm_cornerWait = m_cornerStable = 0;\n','\tm_cornerLastHeading = 0;\n']:
            actual=actual.replace(line,'')
        for change in json.loads((root/'smooth_motion_patch.json').read_text(encoding='utf-8')):
            assert expected.count(change['before'])==1
            expected=expected.replace(change['before'],change['after'])
        expected=omit_shooting_functions(expected)
        actual=omit_shooting_functions(actual)
    if name=='DecisionMakingx.h':
        expected=expected.replace('int m_shootSide = 0;','int m_shootSide = 0;\n\tdouble m_positionError = 0; // Per-run PD history, never shared across robots/runs.')
        actual=actual.replace('#include "../ShotApproach.hpp"\n','').replace('#include "../TransitionGuide.hpp"\n','')
        a=actual.index('\t// BEGIN TRANSITION STATE');b=actual.index('\n',actual.index('// END TRANSITION STATE',a))+1
        actual=actual[:a]+actual[b:]
        start=actual.index('\tfira::std13::ShotApproach m_shotApproach;')
        end=actual.index('\n',actual.index('double m_cornerGoalY = 0;',start))+1
        actual=actual[:start]+actual[end:]
    assert actual==expected, f'Unreviewed change to {name}'
print('PASS: legacy source matches original plus portability/reset fixes, reviewed smooth-transition patch, and separately tested shooting')
