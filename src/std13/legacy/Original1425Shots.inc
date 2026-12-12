// Restored 14:25 shot flow: centre target and fixed 0.12-radian heading gate.
int CDecisionMakingx::choosebestpt_1425(dbROBOTPOSTURE pRobotInford,
	BallInformation& ball, dbPOINT* pt, dbPOINT* target)
{
	//choosebestpt_1425(pRobotInford, ball, &goal, &shootpt)
	dbPOINT All_Obstacles[13] = {
		{ 55, 150},		// A
		{ 55, 120},		// B
		{ 55, 60},		// C
		{ 55, 30},		// D
		{ 110, 150},	// E
		{ 110, 120},	// F
		{ 110, 90 },	// G
		{ 110, 60},		// H
		{ 110, 30},		// I
		{ 165, 150},	// J
		{ 165, 120},	// K
		{ 165, 60},		// L
		{ 165, 30},		// M
	};
	
	dbPOINT ballpt, targetpt1, targetpt2;

	targetpt1.x = 220;//球门上边界
	targetpt1.y = 90;//105 (13取7无守门员, 瞄正中)
	targetpt2.x = 220;//球门下边界
	targetpt2.y = 90;//75

	ballpt.x = ball.x;
	ballpt.y = ball.y;

	dbPOINT robot;
	robot.x = pRobotInford.x;
	robot.y = pRobotInford.y;
	
	if (  robot.y> ball.y)
	{
		*pt = targetpt2;
	}
	else
	{
		*pt = targetpt1;
	}
	// 停顿500毫秒

	target->x = ball.x - (pt->x - ball.x) / cn_2PointsDist(*pt, ballpt) * 10;//(165,90)  165-(220-165)/57*10=155

	target->y = ball.y - (pt->y - ball.y) / cn_2PointsDist(*pt, ballpt) * 10;//90-15/57*10=87
	

	return 1;
}

int CDecisionMakingx::CS_ToPositionNew_1425(dbROBOTPOSTURE* robot, ballInformation ball, dbPOINT directionpt,
	double samespeed, int IfEndprocess, dbLRWheelVelocity* pSpeed, dbPOINT pt)
{
	// directionpt = 球后方的射门点(choosebestpt_1425 算出, 球->球门 反方向 10cm)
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
		ToPositionPD(robot, via, SpeedShoot, 20, pSpeed);
		if (fabs(lateral) < 2.5 && along < -6 && along > -18)	// 已在球正后方的射门线上
			isArriveFlag = 1;
	}

	if (isArriveFlag)
	{
		// 只认车头对准(原按 pi 取模, 车尾对准也冲 = 倒着射门)
		double shootAngle = atan2(uy, ux);
		double e = cn_AngleTrim2PI(robot->theta - shootAngle);
		if (e > pi) e = 2 * pi - e;
		if (e < 0.12)
		{
			dbPOINT through;	// 冲过球 30cm, 保证把球送出去
			through.x = ball.x + ux * 30;
			through.y = ball.y + uy * 30;
			ToPositionPD(robot, through, SpeedShoot, SpeedShoot, pSpeed);
		}
		else
		{
			TurnFrontToAngle(robot, shootAngle, pSpeed);
		}
	}
	return 1;
}

int CDecisionMakingx::Vect_MidShoot1_1425(dbROBOTPOSTURE pRobotInford, BallInformation& ball, dbLRWheelVelocity* pSpeed)
{
	dbPOINT	goal, ballPt, shootpt, pt;
	static int k = 0;
	double delta, angletemp;
	delta = 10;
	ballPt = ball;

	goal.x = wallright ;
	goal.y = walltop / 2+8;


	choosebestpt_1425(pRobotInford, ball, &goal, &shootpt);//车选择最佳射门点goal

	dbPOINT robot;
	robot.x = pRobotInford.x;
	robot.y = pRobotInford.y;
	//shootpt(155,87)
	pt.x = (ball.x + shootpt.x) / 2;//160
	pt.y = (ball.y + shootpt.y) / 2;//88.5
	
	for (int t = 1; t <= 5; t++)
	{
		CS_ToPositionNew_1425(&pRobotInford, ballPt, shootpt, 50, 0, pSpeed, pt);

	}

	return 1;
}
