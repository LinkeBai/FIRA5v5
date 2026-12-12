from pathlib import Path
p=Path('src/std13/legacy/DecisionMakingx.cpp');s=p.read_text(encoding='utf-8');a=s.index('int CDecisionMakingx::ToPositionPD(');b=s.index('int CDecisionMakingx::ToPositionPD1(',a);f=s[a:b]
f=f.replace('\tif (distance > 25)','\tm_audit["pd_target_x"]=Target.x;m_audit["pd_target_y"]=Target.y;m_audit["pd_distance"]=distance;\n\tm_audit["pd_relative_theta"]=theta;m_audit["pd_previous_error"]=theta_e2;m_audit["pd_speed"]=speed;\n\tm_audit["pd_kp"]=m_MoveParameter.kp4pospd;m_audit["pd_kd"]=m_MoveParameter.kd4pospd;\n\tm_audit["pd_max_angle"]=m_AngleParameter.MaxAngle;\n\tif (distance > 25)',1)
f=f.replace('\t\t\tTurnToPointPD(pROBOTPOSTURE, Target,','\t\t\tm_audit["pd_inplace_turn"]=1;\n\t\t\tTurnToPointPD(pROBOTPOSTURE, Target,')
f=f.replace('\t\tpLRWheelVelocity->LeftValue = speed * move_sign','\t\tm_audit["pd_move_sign"]=move_sign;m_audit["pd_turn_sign"]=clock_sign;m_audit["pd_error"]=theta_e1;\n\t\tpLRWheelVelocity->LeftValue = speed * move_sign')
p.write_text(s[:a]+f+s[b:],encoding='utf-8')
