// Extracted from the SHA256-verified 14:42 snapshot; only function name changed.
int CDecisionMakingx::CS_ToPositionNew_1442(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt,
	double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed, dbPOINT pt)
{
    m_auditReason="shot_entry";
    m_audit["shot_robot_x"]=robot->x;m_audit["shot_robot_y"]=robot->y;m_audit["shot_robot_heading"]=robot->theta;
    m_audit["ball_x"]=ball.x;m_audit["ball_y"]=ball.y;m_audit["shot_point_x"]=directionpt.x;m_audit["shot_point_y"]=directionpt.y;
    if(fabs(std::remainder(robot->theta-m_cornerLastHeading,2*pi))<0.015) ++m_cornerStable;
    else m_cornerStable=0;
    m_cornerLastHeading=robot->theta;
    if(m_cornerWait>0){m_auditReason="shot_wait_countdown";--m_cornerWait;pSpeed->LeftValue=pSpeed->RightValue=0;return 1;}
    if(m_cornerCommitted) {
        const double alongStrike=(ball.x-robot->x)*cos(m_cornerHeading)+(ball.y-robot->y)*sin(m_cornerHeading);
        const double crossStrike=-(ball.x-robot->x)*sin(m_cornerHeading)+(ball.y-robot->y)*cos(m_cornerHeading);
        if(alongStrike < -3 || fabs(crossStrike)>8 || robot->x>215) {
            m_auditReason="shot_commit_cancel";m_cornerCommitted=false;isArriveFlag=0;
        } else {
            m_auditReason="shot_committed_drive";m_audit["strike_along"]=alongStrike;m_audit["strike_cross"]=crossStrike;
            const double turn=(std::max)(-7.0,(std::min)(7.0,7*std::remainder(m_cornerHeading-robot->theta,2*pi)));
            pSpeed->LeftValue=SpeedShoot-turn;pSpeed->RightValue=SpeedShoot+turn;
            return 1;
        }
    }
	// directionpt = 球后方的射门点(choosebestpt 算出, 球->球门 反方向 10cm)
	// 射门方向 u = 射门点 -> 球
	double ux = ball.x - directionpt.x, uy = ball.y - directionpt.y;
	double ul = sqrt(ux * ux + uy * uy);
	if (ul < 1e-6) { ux = 1; uy = 0; ul = 1; }
	ux /= ul; uy /= ul;

	dbPOINT robotpt;
	robotpt.x = robot->x;
	robotpt.y = robot->y;
	double rx = robot->x - ball.x, ry = robot->y - ball.y;
	double along = rx * ux + ry * uy;          // <0: 车在球后方(正确一侧)
	double lateral = rx * (-uy) + ry * ux;     // 车偏离射门线的横向距离(带符号)
    const double ballBearing=atan2(ball.y-robot->y,ball.x-robot->x);
    const double centreRayGoal=ball.y+(222.15-ball.x)*tan(ballBearing);
    const bool centreRayCorner=cos(ballBearing)>0.2 &&
        (m_cornerGoalY<90 ? centreRayGoal>=73 && centreRayGoal<=78 : centreRayGoal>=102 && centreRayGoal<=107);

    m_audit["shot_along"]=along;m_audit["shot_lateral"]=lateral;m_audit["ball_bearing"]=ballBearing;m_audit["centre_ray_goal_y"]=centreRayGoal;m_audit["centre_ray_corner"]=centreRayCorner;
	if (isArriveFlag)
	{
		// 被甩开/越过球/贴到球门边还没进 -> 重新绕到球后面再来
		if (along > 3 || fabs(lateral) > 6 || robot->x > 212)
			isArriveFlag = 0;
	}

	if (!isArriveFlag)
	{
		// 连续目标点(原为按 14cm 阈值在"侧后绕行点/射门点"间切换, 车停在阈值上
		// 前后换向 17 次、磨 8 秒, 真机实锤): 偏离射门线越多目标越往球后退;
		// 车在球旁/前方(along>-8)时再往侧面让, 越靠前让得越多——处处连续, 不抖
		if (fabs(lateral) > 3 || m_shootSide == 0)
			m_shootSide = (lateral >= 0) ? 1 : -1;	// 迟滞: 贴近射门线时保持上一次的绕行方向
		double back = 10 + 0.7 * fabs(lateral);
		if (back > 28) back = 28;
		double sideOff = (along + 8) * 1.0;
		if (sideOff < 0) sideOff = 0;
		if (sideOff > 16) sideOff = 16;
		dbPOINT via;
		via.x = ball.x - ux * back + (-uy) * m_shootSide * sideOff;
		via.y = ball.y - uy * back + ux * m_shootSide * sideOff;
		if (via.y < 8) via.y = 8;
		if (via.y > 172) via.y = 172;
        m_auditReason="shot_approach_via";m_audit["via_x"]=via.x;m_audit["via_y"]=via.y;
		ToPositionPD(robot, via, SpeedShoot, 20, pSpeed);
		if (fabs(lateral) < (m_controlFixes?1.2:0.6) && along < -6 && along > -18 && centreRayCorner)	// 已在球正后方的射门线上
			isArriveFlag = 1;
	}

    if (isArriveFlag)
    {
        // Aim through the actual ball centre, not merely parallel to its ideal line.
        const double shootAngle=atan2(ball.y-robot->y,ball.x-robot->x);
        const double error=std::remainder(shootAngle-robot->theta,2*pi);
        const double offset=-(ball.x-robot->x)*sin(robot->theta)+(ball.y-robot->y)*cos(robot->theta);
        const double impact=robot->theta+asin((std::max)(-1.0,(std::min)(1.0,offset/7.15)));
        const double projected=ball.y+(222.15-ball.x)*tan(impact);
        const bool corner=cos(impact)>0.2 && (m_cornerGoalY<90 ? projected>=73 && projected<=78 : projected>=102 && projected<=107);
        m_audit["shot_heading_error"]=error;m_audit["shot_impact_heading"]=impact;m_audit["shot_projected_goal_y"]=projected;m_audit["shot_corner_allowed"]=corner;
        const bool alignmentLost=m_controlFixes ? (fabs(lateral)>3.0 || along>-3 || cos(ballBearing)<=0.2) : (fabs(lateral)>0.8 || !centreRayCorner);
        m_audit["alignment_lost"]=alignmentLost;m_audit["alignment_exit_lateral_cm"]=m_controlFixes?3.0:0.8;
        if(alignmentLost) {m_auditReason="shot_alignment_cancel";isArriveFlag=0;pSpeed->LeftValue=pSpeed->RightValue=0;return 1;}
        if(fabs(error)<0.05 && corner) {
            if(m_cornerStable<5){m_auditReason="shot_wait_stable";pSpeed->LeftValue=pSpeed->RightValue=0;return 1;}
            m_auditReason="shot_commit";m_cornerCommitted=true;
            m_cornerHeading=shootAngle;
            pSpeed->LeftValue=pSpeed->RightValue=SpeedShoot;
        } else {
            m_auditReason="shot_rotate_align";
            const double turn=std::copysign((std::max)(4.0,(std::min)(12.0,14*fabs(error))),error);
            pSpeed->LeftValue=-turn;pSpeed->RightValue=turn;
            m_cornerStable=0;
            m_cornerWait=(!m_controlFixes && fabs(error)<0.15)?12:0;
        }
    }
    return 1;
}
