from pathlib import Path
p=Path('src/std13/legacy/DecisionMakingx.cpp');s=p.read_text(encoding='utf-8');a=s.index('bool CDecisionMakingx::CirclePassTargetlbj_M2');b=s.index('\n}',a)+2;f=s[a:b]
needle='\t\tdouble angle_O2r = cn_LineAngle(Object, robotpt);'
blend='''        if(m_controlFixes && dist<=circle_r) {
            const double radial=cn_LineAngle(Object,robotpt);
            const double tangent=radial-clock*.5*pi;
            const double correction=clock*.05*pi*(circle_r-dist)/14;
            const double orbit=tangent+correction;
            double escape=std::clamp((8.0-dist)/4.0,0.0,1.0);
            escape=escape*escape*(3-2*escape);
            disireangle=orbit+escape*std::remainder(radial-orbit,2*pi);
            m_audit["escape_blend"]=escape;
            m_auditReason="circle_continuous_recovery";
        }
'''
f=f.replace(needle,blend+needle);assert f.count('circle_continuous_recovery')==2
p.write_text(s[:a]+f+s[b:],encoding='utf-8')
p=Path('src/std13/legacy/Baseline1442Shots.inc');s=p.read_text(encoding='utf-8');s=s.replace('fabs(lateral) < 0.6','fabs(lateral) < (m_controlFixes?1.2:0.6)')
s=s.replace('if(fabs(lateral)>0.8 || !centreRayCorner)', 'const bool alignmentLost=m_controlFixes ? (fabs(lateral)>3.0 || along>-3 || cos(ballBearing)<=0.2 || centreRayGoal<71 || centreRayGoal>109) : (fabs(lateral)>0.8 || !centreRayCorner);\n        m_audit["alignment_lost"]=alignmentLost;m_audit["alignment_exit_lateral_cm"]=m_controlFixes?3.0:0.8;\n        if(alignmentLost)')
s=s.replace('m_cornerWait=fabs(error)<0.15?12:0;','m_cornerWait=(!m_controlFixes && fabs(error)<0.15)?12:0;')
p.write_text(s,encoding='utf-8')
