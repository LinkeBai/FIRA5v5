
#include "stdafx.h"
#include "pch.h"
#include "geometry.h"
#include "Globe.h"


static integer c__1 = 1;
static integer c__2 = 2;

dbPOINT getValLine(char mode, double lp, Formulation* FormuParam)
{
	dbPOINT point = {-1, -1};
	if (mode == 'x')
	{
		point.x = lp;
		if (FormuParam->b == 0)
		{
			point = { -1, -1 };//错误使用
		}
		else
		{
			point.y = (-FormuParam->a * lp - FormuParam->c) / FormuParam->b;
		}
		return point;
	}
	if (mode == 'y')
	{
		point.y = lp;
		if (FormuParam->a == 0)
		{
			point = { -1, -1 };//错误使用
		}
		else
		{
			point.x = (-FormuParam->b * lp - FormuParam->c) / FormuParam->a;
		}
		return point;
	}
	return point;
}
dbPOINT getValCircle(double angle_R, CIRCLEFORMULATION* pCircle)
{
	dbPOINT point;
	double dx, dy;
	dx = pCircle->r * cos(angle_R);
	dy = pCircle->r * sin(angle_R);
	point.x = dx + pCircle->x;
	point.y = dy + pCircle->y;
	return point;
}

/*********** chen ning *******************/
int CalcuFormat(POINT P2, POINT P1, Formulation *Param)
{//----------- calculate the line P1 and P2's formulation according to
	//the format aY = bX + c, a=x1-x2,b=y1-y2, c=x1*y2-x2*y1.
	// return 1 if (x2-x1) > 0, return -1 if (x2-x1) < 0
	// else return 0. the returned value can be used to determine 
	// the line's normal direction.
	//nextstep:aY + bX + c = 0, a = x1-x2,b=y2-y1,c=x2*y1-x1*y2. 
	Param->a = double(P2.x) - double(P1.x);
	Param->b = double(P2.y) - double(P2.y);
	Param->c =double(P1.y)*double(P2.x) - double(P2.y)*double(P1.x);
	if(Param->a > 0)
		return 1;
	if(Param->a < 0)
		return -1;
	return 0;
};
int IsInVectorRegion(POINT A, POINT P1, POINT P2)
{//--- calculate to see if point A is in the normal area of line P1,P2.
	// the line's direction is from P1 to P2. the line's normal direction
	// is decided by the counter-clockwise rule.
	// return 1 if is, return -1 if not, otherwise return 0.
	// use nature coordinate!
	Formulation param;
	int k, i = CalcuFormat(P2, P1, &param);
	double y;
	if((param.a == 0) && (param.b == 0))
		return -2;		//illegal data
	if(!i)
	{
		i = param.b>0 ? 1 : -1;
		if(-param.c/param.b > A.x)
			k = 1;
		else
			k = (A.x - (int)(param.c/param.b))==0 ? 0 : 1;
		return i * k;
	};
	if(param.b == 0)
	{
		if(param.c/param.a < A.y)
			k = 1;
		else
			k = ((int)(param.c/param.a) - A.y)==0 ? 0 : 1;
			return i * k;
	};
	y = (param.b * A.x + param.c)/param.a;
	if(A.y > (int)y)
		k = 1;
	else
		k = A.y == (int)y ? 0 : 1;
	return i * k;
}
int IsInObject(POINT A, POINT *points, int number)
{
	//calculate to see if point A is in the object decided by the points.
	//return 1 if is, return -1 if not, return 0 if A is right on the edge.
	if(number<3)
		return -2;
	int i, cross=0, r;
	for(i=0; i<number-1;i++)
	{
		if(r = IsInVectorRegion(A, points[i], points[i+1]) < 0)
			return -1;
		if (r==0) 
			cross++;
	}
	if(r = IsInVectorRegion(A, points[i], points[0]) < 0)
		return -1;
	if (r==0) 
		cross++;
    if (cross)
		return 0;
	return 1;
}
int IsInObject(POINT A, POINT O, int radian)
{
	int r = (O.x - A.x) * (O.x - A.x) + (O.y - A.y) * (O.y - A.y);
	if((r = r - radian * radian) > 0)
		return -1;
	if(r==0)
		return 0;
	return 1;
}
int gmFormulate(POINT P1, POINT P2, Formulation *FormuParam)
{//---------aX + bY + c = 0, b = x1-x2,a=y2-y1,c=x2*y1-x1*y2 -----按比例
	FormuParam->a = double(P2.y) - double(P1.y);
	FormuParam->b = double(P1.x) - double(P2.x);
	FormuParam->c = double(P2.x)*double(P1.y) - double(P1.x)*double(P2.y);
	return 0;
}
int gmIsInVectorRegion(POINT A, POINT P1, POINT P2)
{
	if((P1.x == P2.x)&&(P1.y==P2.y))
		return -2;//same points, no direction
	Formulation lineformu;
	double y;
	gmFormulate(P1, P2, &lineformu);
	if(lineformu.b == 0)
	{
		if(A.x == (-lineformu.c/lineformu.a))
			return 0;
		if((A.x+lineformu.c/lineformu.a)*(double(P2.y) -double(P1.y))>0)
			return -1;
		else
			return 1;
	}
	else
		y = -(lineformu.a*A.x + lineformu.c)/lineformu.b;
	if(y==A.y)
		return 0;
	if(lineformu.a == 0)
	{
		if((A.y + lineformu.c/lineformu.b)*(double(P2.x) - double(P1.x))>0)
			return 1;
		else
			return -1;
	}
	if((y-A.y)*(double(P2.y)-double(P1.y))*(double(P2.x)-double(P1.x))>0)
		return -1;
	else
		return 1;
	return 2;
}

int StdLineForm(dbPOINT point, double angle, LINEFORMULATION *Result)
{
//点斜式直线求出标准方程
	double cn_pi = acos(-1.0);
	if((angle - cn_pi/2) == 0)
	{
		Result->a = 1;
		Result->b = 0;
		Result->c = -point.x;
	}
	else
	{
		Result->a = -tan(angle);
		Result->b = 1;
		Result->c = tan(angle)*point.x - point.y;
	}
	return 1;
}

int StdLineForm(dbPOINT P1, dbPOINT P2, Formulation *FormuParam)//已知两点，求出两点所确定的直线
{//---------aX + bY + c = 0, b = x1-x2,a=y2-y1,c=x2*y1-x1*y2
	FormuParam->a = P2.y - P1.y;
	FormuParam->b = P1.x - P2.x;
	FormuParam->c = P2.x*P1.y - P1.x*P2.y;
	return 0;
}
int StdLineForm(POINT P1, POINT P2, Formulation *FormuParam)
{//---------aX + bY + c = 0, b = x1-x2,a=y2-y1,c=x2*y1-x1*y2
	FormuParam->a = double(P2.y) - double(P1.y);
	FormuParam->b = double(P1.x) - double(P2.x);
	FormuParam->c = double(P2.x)*double(P1.y) - double(P1.x)*double(P2.y);
	return 0;
}
int cn_VectorRegion(dbPOINT A, dbPOINT P1, dbPOINT P2)
{
	if((P1.x == P2.x)&&(P1.y==P2.y))
	return -2;//same points, no direction
	double u, cn_pi = acos(-1);
	double theta = atan2(P2.y-P1.y, P2.x-P1.x);
	if((theta == cn_pi/2) || (theta == -cn_pi/2))
	{
		u = (A.x - P1.x) * theta;
		if(u>0)
			return -1;
		else
			if(u<0)
				return 1;
			return 0;
	};
	if(((theta>cn_pi/2)&&(theta<=cn_pi))||((theta<0)&&(theta>-cn_pi/2)))
		theta = -theta;
	Formulation lineformu;
	StdLineForm(P1, P2, &lineformu);
	u = -(lineformu.a*A.x+lineformu.c)/lineformu.b;
	if((A.y - u)*theta>0)
		return 1;
	else
		if((A.y - u)*theta<0)
			return -1;
	return 0;
}
int cn_VectorRegion(POINT A, POINT P1, POINT P2)
{//to see if point A is in the vector region of P1、P2
	if((P1.x == P2.x)&&(P1.y==P2.y))
	return -2;//same points, no direction
	double u, cn_pi = acos(-1);
	double theta = atan2(double(P2.y)-double(P1.y), double(P2.x)-double(P1.x));
	if(P2.x == P1.x)
	//if((theta == cn_pi/2) || (theta == -cn_pi/2))
	{
		u = (double(A.x) - double(P1.x)) * theta;
		if(u>0)
			return -1;
		else
			if(u<0)
				return 1;
			return 0;
	};
	if(P2.y == P1.y)
	{
		if((P2.x - P1.x)*(P1.y - A.y) > 0)
			return -1;
		else
			if((P2.x - P1.x)*(P1.y - A.y) == 0)
				return 0;
		return 1;
	}
	if(((theta>cn_pi/2)&&(theta<=cn_pi))||((theta<0)&&(theta>-cn_pi/2)))
		theta = -theta;
	Formulation lineformu;
	StdLineForm(P1, P2, &lineformu);
	u = -(lineformu.a*A.x+lineformu.c)/lineformu.b;
	if((A.y - u)*theta>0)
		return 1;
	else
		if((A.y - u)*theta<0)
			return -1;
	return 0;
}

int cn_2LinesCrossPoint(Formulation *Line1, Formulation *Line2, dbPOINT *Result)
{//get Line1 and Line2's cross point, return -1 if no cross point, otherwise return 1.
	double dt = Line1->a*Line2->b - Line2->a*Line1->b;
	if( dt == 0)
		return -1;
	if(Result!=NULL)
	{
		Result->x = (Line1->b*Line2->c - Line2->b*Line1->c)/dt;
		Result->y = (Line1->c*Line2->a - Line2->c*Line1->a)/dt;
	}
	return 1;
}

int cn_2LinesCrossPoint(dbPOINT A1, dbPOINT A2, dbPOINT B1, dbPOINT B2, dbPOINT *Result)
{
	Formulation lineA, lineB;
	StdLineForm(A1, A2, &lineA);
	StdLineForm(B1, B2, &lineB);
	return cn_2LinesCrossPoint(&lineA, &lineB, Result);
}

//////////////////////求中垂线，和中点//////////////////////////////////////////////////////////
double cn_2PointPerpendLine(dbPOINT A, dbPOINT B, LINEFORMULATION *pResult, dbPOINT *pPointCross)
{
	dbPOINT Pt;
    Formulation b2rline,targetline;
    double ball_robot_dis;
    StdLineForm(A, B, &b2rline);
    ball_robot_dis=cn_2PointsDist(A , B);
    //求中点
	dbPOINT temppt,cs_pt1,cs_pt2;
    CIRCLEFORMULATION cs_circle;
	cs_circle.x = A.x;
	cs_circle.y = A.y;
	cs_circle.r = ball_robot_dis/2;		//12
	cn_LineCircleCross(&b2rline,&cs_circle,&cs_pt1,&cs_pt2);
    if(cn_2PointsDist(B,cs_pt1 )>2.5*cn_2PointsDist(A,cs_pt1 ))
	{
        temppt=cs_pt2;
	}
	else
	{
        temppt=cs_pt1;
	}
    return cn_PointPerpendLine(temppt,&b2rline,pResult,pPointCross);
}

////////////////////////求等分点//////////////////////////////////////
int cn_2Points_a_equalPoint(dbPOINT A, dbPOINT B, double a, dbPOINT C)
{
	C.x = (B.x + a*A.x)/(1 + a);
	C.y = (B.y + a*A.y)/(1 + a);
	return 1;
}
////////////////////////求点到直线的距离//////////////////////////////
int cn_PointToLineDistance(dbPOINT A,LINEFORMULATION *Line,double d)
{
    d = fabs(Line->a*A.x+Line->b*A.y+Line->c)/sqrt(Line->a*Line->a+Line->b*Line->b);
	return 1;
}

int cn_LineCircleCross(LINEFORMULATION *pLine, CIRCLEFORMULATION *pCircle, dbPOINT *Point1, dbPOINT *Point2)//求直线和圆的交点，如果没有则返回-1，只有一个则返回0，有两个则返回1，*Point1, *Point2这两个点则对应要返回的交点
{//get line and circle's cross points, return -1 if no cross, 0 if there is one cross
//point, return 1 otherwise.
	double delta;
	delta = (pow(pLine->a,2) + pow(pLine->b,2))*pow(pCircle->r,2) - 
		pow(pLine->a*pCircle->x + pLine->b*pCircle->y + pLine->c, 2);
	if(delta<0)
		return -1;//no cross point
	delta = sqrt(delta);
	Point1->x = ((pow(pLine->b,2)*pCircle->x - pLine->a*pLine->b*pCircle->y - 
		pLine->a*pLine->c) + pLine->b*delta)/(pow(pLine->a,2) + pow(pLine->b,2));
	Point1->y = ((pow(pLine->a,2)*pCircle->y - pLine->a*pLine->b*pCircle->x - 
		pLine->b*pLine->c) - pLine->a*delta)/(pow(pLine->a,2) + pow(pLine->b,2));
	Point2->x = ((pow(pLine->b,2)*pCircle->x - pLine->a*pLine->b*pCircle->y - 
		pLine->a*pLine->c) - pLine->b*delta)/(pow(pLine->a,2) + pow(pLine->b,2));
	Point2->y = ((pow(pLine->a,2)*pCircle->y - pLine->a*pLine->b*pCircle->x - 
		pLine->b*pLine->c) + pLine->a*delta)/(pow(pLine->a,2) + pow(pLine->b,2));
	if(delta==0)
		return 0;
	return 1;
}

int cn_LineCircleCross(dbPOINT A, dbPOINT B, CIRCLEFORMULATION *pCircle, dbPOINT *Point1, dbPOINT *Point2)
{
	LINEFORMULATION line;
	StdLineForm(A, B, &line);
	return cn_LineCircleCross(&line, pCircle, Point1, Point2);
}

int cn_2CirclesCross(CIRCLEFORMULATION *pCircle1, CIRCLEFORMULATION *pCircle2, dbPOINT *Point1, dbPOINT *Point2)
{//get 2 circle's cross point, return -1 if no cross point, otherwise return 1
	LINEFORMULATION line;
	line.a = 2.0*(pCircle2->x - pCircle1->x);
	line.b = 2.0*(pCircle2->y - pCircle1->y);
	line.c = pow(pCircle2->r,2) - pow(pCircle1->r,2) - 
		(pow(pCircle2->x,2) - pow(pCircle1->x,2)) - (pow(pCircle2->y,2) - pow(pCircle1->y,2));
	return cn_LineCircleCross(&line, pCircle1, Point1, Point2);
}

double cn_LineAngle(LINEFORMULATION *pLine)
{
	double theta = atan2(pLine->a, -pLine->b);
	return cn_AngleTrimPI(theta);
}

double cn_LineAngle(POINT A, POINT B)///////
{// Calculate the angle between line AB and the x-axis, the result is between 0-2*Pi,
// and the line's direction is from A to B.
	double angle=atan2(double(B.y)-double(A.y), double(B.x)-double(A.x));
	double cn_pi = acos(-1.0);
	if(angle<0)
		angle += 2*cn_pi;
	return angle;
}

int cn_IsPointInSegment(dbPOINT Pt, dbPOINT A, dbPOINT B)
{
	double d1, d2;
	d1 = cn_2PointsDist(Pt, A);
	d2 = cn_2PointsDist(Pt, B);
	if(fabs(d1 + d2 - cn_2PointsDist(A, B)) < 0.0000000001)
		return 1;
	return -1;
}

int cn_IsPointInArc(dbPOINT Pt, CIRCLEFORMULATION *pCircleFormulation, double sTheta, double dTheta)
{// in this section the delta arc's direction  obeys the anticlockwise!
	double d = pow(Pt.x - pCircleFormulation->x, 2) + pow(Pt.y - pCircleFormulation->y, 2);
	if(fabs(d - pCircleFormulation->r) >= 0.0000000001)
		return -1;
	double theta1, theta2, theta;
	dbPOINT o;
	o.x = pCircleFormulation->x;
	o.y = pCircleFormulation->y;
	theta = sTheta + dTheta;
	d = cn_LineAngle(o, Pt);
	theta1 = cn_AngleTrim2PI(fabs(d - sTheta));
	theta2 = cn_AngleTrim2PI(fabs(theta - d));
	if(fabs(theta1 + theta2 - fabs(dTheta))<0.0000000001)
		return 1;
	return -1;
}

double cn_LineAngle(dbPOINT A, dbPOINT B)
{// Calculate the angle of line AB and the x-axis, the result is between 0-2*Pi
// and the line's direction is from A to B.
	double cn_pi = acos(-1.0);
	double angle=atan2(B.y-A.y, B.x-A.x);
	if(angle<0)
		angle += 2*cn_pi;
	return angle;
}

int cn_PointPerpendLine(dbPOINT Point, LINEFORMULATION *pLine, LINEFORMULATION *pResult, dbPOINT *pPointC)
{
	double angle = cn_LineAngle(pLine);
	angle += Pi/2;
	StdLineForm(Point, angle, pResult);//得到垂线pResult
	cn_2LinesCrossPoint(pLine, pResult, pPointC);//得到交点pPoint
	return 1;
}

int cn_PointPerpendLine(dbPOINT Point, dbPOINT A, dbPOINT B, LINEFORMULATION *pResult, dbPOINT *pPointCross)
{//过一点求得垂直于一条直线的方程和交点
	LINEFORMULATION line;
	StdLineForm(A, B, &line);
	return cn_PointPerpendLine(Point, &line, pResult, pPointCross);
}

int cn_PointInLineSegment(dbPOINT A, dbPOINT B, double Distance, dbPOINT *Result)
{//obtain the point which distance from A is Distance and location is in linesegment AB.
	double angle = cn_LineAngle( A, B);
	Result->x = A.x + Distance * cos(angle);
	Result->y = A.x + Distance * sin(angle);
	return 0;
}
int cn_PointDistanceInLine(dbPOINT A, dbPOINT B, double Distance, dbPOINT *Result1, dbPOINT *Result2)
{//obtain the 2 points which distance from A is Distance and location is in line AB.
	double angle = cn_LineAngle( A, B);
	Result1->x = A.x + Distance * cos(angle);
	Result1->y = A.x + Distance * sin(angle);
	Result2->x = A.x - Distance * cos(angle);
	Result2->y = A.x - Distance * sin(angle);
	return 0;
}

int cn_PointSlopeLine(dbPOINT point, double angle, LINEFORMULATION *Result)
{//点斜式直线求出标准方程
	double cn_pi = acos(-1);
	if((angle - cn_pi/2) == 0)
	{
		Result->a = 1;
		Result->b = 0;
		Result->c = -point.x;
	}
	else
	{
		Result->a = -tan(angle);
		Result->b = 1;
		Result->c = tan(angle)*point.x - point.y;
	}
	return 0;
}


int cn_DistanceLines(LINEFORMULATION *pRefLine, double Distance, LINEFORMULATION *Result1, LINEFORMULATION *Result2)
{//get the 2 lines that parallel the given line with the given distance
	*Result1 = *pRefLine;
	*Result2 = *pRefLine;
	if(pRefLine->a==0)
	{
		Result1->c = pRefLine->c + pRefLine->b * Distance;
		Result2->c = pRefLine->c - pRefLine->b * Distance;
		return 1;
	}
	double theta = cn_LineAngle(pRefLine);
	Result1->c = pRefLine->c + pRefLine->a * Distance / sin(theta);
	Result2->c = pRefLine->c - pRefLine->a * Distance / sin(theta);
	return 1;
}

int cn_2SectionsCross(POINT A, POINT B, POINT C, POINT D, POINT* P)
{//to see if the 2 line segments, AB and CD, cross. If does, the returned 
// value is 1, the returned value is -1 if not, return 0 if the crosspoint
// is in one of the 2 segments rightaway.
	int i = cn_VectorRegion(A, C, D);
	int j = cn_VectorRegion(B, C, D);
	if(i*j==1)
		return -1;//same side
	int m = cn_VectorRegion(C, A, B);
	int n = cn_VectorRegion(D, A, B);
	if(m*n==1)
		return -1;//same side, no cross point
	if(P!=NULL)
	{
		Formulation lineformu1;
		StdLineForm(A, B, &lineformu1);
		Formulation lineformu2;
		StdLineForm(C, D, &lineformu2);
		P->x = (int)((lineformu1.b*lineformu2.c - lineformu2.b*lineformu1.c)
					/(lineformu1.a*lineformu2.b - lineformu2.a*lineformu1.b));
		P->y = (int)((lineformu1.c*lineformu2.a - lineformu2.c*lineformu1.a)
					/(lineformu1.a*lineformu2.b - lineformu2.a*lineformu1.b));
	}
	if((i*j==0)||(m*n==0))
		return 0;
	return 1;
}
int cn_2SectionsCross(dbPOINT A, dbPOINT B, dbPOINT C, dbPOINT D, dbPOINT* P)
{//to see if the 2 line segments, AB and CD, cross. If does, the returned 
// value is 1, the returned value is -1 if not.
	LINEFORMULATION line1, line2;
	StdLineForm(A, B, &line1);
	StdLineForm(C, D, &line2);
	int i = cn_2LinesCrossPoint(&line1, &line2, P);
	if(i==-1)
		return -1;//parallel, P meaningless
	if((cn_LineSegmentHoldin(*P, A, B)==1)&&(cn_LineSegmentHoldin(*P, C, D)==1))
		return 1;
	return -1;
}
double cn_RefractAngle(POINT A, POINT B, POINT C, POINT D)
{//To calculate the refraction angle line AB vs line CD, where
//AB is the master and CD is the slave. The result is between 0 - 2*π.
	double cn_pi = acos(-1.0);
	double masterangle = cn_LineAngle(A, B);
	double slaveangle = cn_LineAngle(C, D);
	if(slaveangle>cn_pi)
		slaveangle -= cn_pi;//limit the slave between 0 ~ π
	double delta = fabs(masterangle - slaveangle);
	double theta = slaveangle - delta;
	theta = theta>=0 ? theta : (2*cn_pi + theta);
	return theta; 
}
double cn_RefractAngle(dbPOINT A, dbPOINT B, dbPOINT C, dbPOINT D)
{//To calculate the refraction angle line AB vs line CD, where
//AB is the master and CD is the slave. The result is between 0 ~ 2*π.
	double cn_pi = acos(-1.0);
	double masterangle = cn_LineAngle(A, B);
	double slaveangle = cn_LineAngle(C, D);
	if(slaveangle>cn_pi)
		slaveangle = cn_AngleTrimPI(slaveangle);//limit the slave between 0 ~ π
	double delta = masterangle - slaveangle;
	double theta = slaveangle - delta;
	theta = cn_AngleTrim2PI(theta);//theta>=0 ? theta : (2*cn_pi + theta);
	return theta; 
}
double cn_PointLineDist(POINT P, POINT A, POINT B)
{//calculate the distance of point P and line AB
	double distance;
	if((A.x==B.x) && (A.y==B.y))//A,B为同一点,返回两点距离
		return sqrt((double(P.y)-double(A.y))*(double(P.y)-double(A.y)) + (double(P.x)-double(A.x))*(double(P.x)-double(A.x)));
	Formulation lineformu;
	StdLineForm(A, B, &lineformu);
	distance = (lineformu.a*P.x + lineformu.b*P.y + lineformu.c)/
				sqrt(lineformu.a*lineformu.a + lineformu.b*lineformu.b);
	return distance;
}

double cn_PointLineDist(dbPOINT Point, LINEFORMULATION *Line)
{
	return (Line->a * Point.x + Line->b * Point.y + Line->c)/
			sqrt(Line->a*Line->a + Line->b*Line->b);
}

double cn_PointLineDist(dbPOINT P, dbPOINT A, dbPOINT B)
{//calculate the distance of point P and line AB
	double distance;
	if((A.x==B.x) && (A.y==B.y))//A,B为同一点,返回两点距离
		return sqrt((P.y-A.y)*(P.y-A.y) + (P.x-A.x)*(P.x-A.x));
	Formulation lineformu;
	StdLineForm(A, B, &lineformu);
	distance = (lineformu.a*P.x + lineformu.b*P.y + lineformu.c)/
				sqrt(lineformu.a*lineformu.a + lineformu.b*lineformu.b);
	return distance;
}
double cn_2PointsDist(POINT A, POINT B)
{
	return sqrt((double(B.y)-double(A.y))*(double(B.y)-double(A.y)) + (double(B.x)-double(A.x))*(double(B.x)-double(A.x)));
}
double cn_2PointsDist(dbPOINT A, dbPOINT B)
{
	return sqrt((B.y-A.y)*(B.y-A.y) + (B.x-A.x)*(B.x-A.x));
}
double distRobot2Pt(RobotInford robot,dbPOINT point)//车到点的距离
{
	return sqrt((robot.x-point.x)*(robot.x-point.x) + (robot.y-point.y)*(robot.y-point.y));
}
double cn_AngleTrim2PI(double theta)
{////trim theta to between 0 and 2pi
	double cn_pi = acos(-1);
	if(theta<-100000000000 || theta >1000000)
		theta = 0;
	while(theta>=2*cn_pi)
		theta -= 2*Pi;
	while(theta<0)
		theta += 2*Pi;
	return theta;
}

double cn_AngleTrimPI(double theta)
{//trim theta to the angle between 0 and Pi
	double cn_pi = acos(-1);
	theta = cn_AngleTrim2PI(theta);
	if(theta>cn_pi)
		theta -= cn_pi;
	return theta;
}

int cn_ArcSegmentCross( CIRCLEFORMULATION *pCircleFormulation, double sTheta, 
	double dTheta, dbPOINT A, dbPOINT B, dbPOINT *pResultA, dbPOINT *pResultB)
{
	dbPOINT p1, p2;
	if(cn_LineCircleCross(A, B, pCircleFormulation, &p1, &p2)==-1)
		return 0;//no cross point
	return 0;
}

int cn_LineSegmentHoldin(dbPOINT P, dbPOINT A, dbPOINT B)
{//to see if P is in the segment AB, return 1 if is, otherwise
//return 0;
	double d1, d2, d3;
	if(&P==NULL || &A==NULL || &B==NULL)
		return 0;
	d1 = cn_2PointsDist(P, A);
	d2 = cn_2PointsDist(P, B);
	d3 = cn_2PointsDist(A, B);
	if(fabs((d1+d2)-cn_2PointsDist(A, B))<0.000000001)
		return 1;
	return -1;
}

void CoordinateTransform(dbROBOTPOSTURE *pNewCoordiante, dbPOINT Target, dbPOINT *Result)
{
	dbPOINT newpoint;
	newpoint.x = Target.x - pNewCoordiante->x;//平移
	newpoint.y = Target.y - pNewCoordiante->y;
	//旋转
	Result->x = newpoint.x*cos(pNewCoordiante->theta) + newpoint.y*sin(pNewCoordiante->theta);
	Result->y = -newpoint.x*sin(pNewCoordiante->theta) + newpoint.y*cos(pNewCoordiante->theta);

}
int cn_SegmentBreak(SEGMENT *pSegment, dbPOINT SrcPoint, dbPOINT ObtPoint, double Radius,  SEGMENT *pSegment1, SEGMENT *pSegment2)
{
	dbPOINT c, d, temp;
	int count=1;
	double angle = cn_LineAngle(pSegment->A, pSegment->B);
	double dist1, dist2;
	dist1 = cn_PointLineDist(SrcPoint, pSegment->A, pSegment->B);
	dist2 = cn_PointLineDist(ObtPoint, pSegment->A, pSegment->B);
	if(dist2>=dist1)
	{
		*pSegment1 = *pSegment;
		return count;
	}
	temp.x = ObtPoint.x + Radius*cos(angle);
	temp.y = ObtPoint.y + Radius*sin(angle);
	cn_2LinesCrossPoint(pSegment->A, pSegment->B, SrcPoint, temp, &d);
	temp.x = ObtPoint.x + Radius*cos(angle + Pi);
	temp.y = ObtPoint.y + Radius*sin(angle + Pi);
	cn_2LinesCrossPoint(pSegment->A, pSegment->B, SrcPoint, temp, &c);
	if(cn_2PointsDist(SrcPoint, temp)>cn_2PointsDist(SrcPoint, c))
	{
		*pSegment1 = *pSegment;
		return count;
	}
	if(cn_LineSegmentHoldin(pSegment->A, c, d)==1 && 
		cn_LineSegmentHoldin(pSegment->B, c, d)==1)
		return count - 1;
	if(cn_LineSegmentHoldin(c, pSegment->A, pSegment->B)==-1 && 
		cn_LineSegmentHoldin(d, pSegment->A, pSegment->B)==-1)
	{
		*pSegment1 = *pSegment;
		return count;
	}
	if(cn_LineSegmentHoldin(c, pSegment->A, pSegment->B) == -1)
	{
		pSegment1->A = d;
		pSegment1->B = pSegment->B;
		return count;
	}
	if(cn_LineSegmentHoldin(d, pSegment->A, pSegment->B) == -1)
	{
		pSegment1->A = pSegment->A;
		pSegment1->B = c;
		return count;
	}
	pSegment1->A = pSegment->A;
	pSegment1->B = c;
	pSegment2->A = d;
	pSegment2->B = pSegment->B;
	return count+1;
}

int cn_SegmentBreak(SEGMENT *pSegment, int Number, dbPOINT SrcPoint, dbPOINT ObtPoint, double Radius)
{
	int i, j;
	SEGMENT s1, s2;
	for(i=0; i<Number; i++)
	{
		j = cn_SegmentBreak(&pSegment[i], SrcPoint, ObtPoint, Radius, &s1, &s2); 
		if(j == 1)
			pSegment[i] = s1;
		else if(j == 0)
		{
			for(j=i; j<Number; j++)//merge
				pSegment[j] = pSegment[j+1];
			Number--;
			i--;
		}
		else
		{
			for(j=Number; j>i; j--)//j==2, break
				pSegment[j] = pSegment[j-1];
			pSegment[i] = s1;
			pSegment[i+1] = s2;
			Number++;
			i++;
			break;//?
		}
	}
	return Number;
}

/*************** end *****************/
/************* zhou yunlong ***************/
int MiddleVerticalLine(dbPOINT point1,dbPOINT point2,Formulation *Formu)
{
	double x,y,k;
    x=(point1.x+point2.x)/2;
	y=(point1.y+point2.y)/2;
	if (point1.x==point2.x)
	{
		Formu->a=0;
		Formu->b=1;
		Formu->c=-y;
	}
	else
		if (point1.y==point2.y)
		{
			Formu->a=1;
			Formu->b=0;
			Formu->c=-x;
		}
		else
		{
			k=tan(atan((point2.y-point1.y)/(point2.x-point1.x))+Pi/2);
			Formu->c=y-k*x;
			Formu->a=k;
			Formu->b=-1;
		}
	return(1);
}

int PointToPointDirectionAngle(dbPOINT Point1,dbPOINT Point2,double *pAngle)
//本函数用于求解从点point1到点point2的方向角，成功返回1，否则，返回0
//求得（0—2pi)之间的弧度方向角存于Angle, 返回Angle
{
	double x,y;
	x=Point2.x-Point1.x;
	y=Point2.y-Point1.y;
	if (x==0 && y==0)
		return 0;
	*pAngle=atan2(y,x);
	if (*pAngle<0)
		*pAngle+=2*Pi;
	return 1;
}
/*************** end ********************/

//////////////////////////////////////////////
//用最小而乘的广义逆法求解超限定线性方程组
//
//by wtq
////////////////////////////////////////////////
int muav(double a[],int m,int n,double u[],double v[],double eps,int ka)
// int muav(a,m,n,u,v,eps,ka)
// int m,n,ka;
//  double eps,a[],u[],v[];//*/
  { //int m,n,ka;
	//double eps,a[],u[],v[];
    int i,j,k,l,it,ll,kk,ix,iy,mm,nn,iz,m1,ks;
    double d,dd,t,sm,sm1,em1,sk,ek,b,c,shh,fg[2],cs[2];
    double *s,*e,*w;
    //void ppp();
    //void sss();
    s=(double *)malloc(ka*sizeof(double));
    e=(double *)malloc(ka*sizeof(double));
    w=(double *)malloc(ka*sizeof(double));
    it=60; k=n;
    if (m-1<n) k=m-1;
    l=m;
    if (n-2<m) l=n-2;
    if (l<0) l=0;
    ll=k;
    if (l>k) ll=l;
    if (ll>=1)
      { for (kk=1; kk<=ll; kk++)
          { if (kk<=k)
              { d=0.0;
                for (i=kk; i<=m; i++)
                  { ix=(i-1)*n+kk-1; d=d+a[ix]*a[ix];}
                s[kk-1]=sqrt(d);
                if (s[kk-1]!=0.0)
                  { ix=(kk-1)*n+kk-1;
                    if (a[ix]!=0.0)
                      { s[kk-1]=fabs(s[kk-1]);
                        if (a[ix]<0.0) s[kk-1]=-s[kk-1];
                      }
                    for (i=kk; i<=m; i++)
                      { iy=(i-1)*n+kk-1;
                        a[iy]=a[iy]/s[kk-1];
                      }
                    a[ix]=1.0+a[ix];
                  }
                s[kk-1]=-s[kk-1];
              }
            if (n>=kk+1)
              { for (j=kk+1; j<=n; j++)
                  { if ((kk<=k)&&(s[kk-1]!=0.0))
                      { d=0.0;
                        for (i=kk; i<=m; i++)
                          { ix=(i-1)*n+kk-1;
                            iy=(i-1)*n+j-1;
                            d=d+a[ix]*a[iy];
                          }
                        d=-d/a[(kk-1)*n+kk-1];
                        for (i=kk; i<=m; i++)
                          { ix=(i-1)*n+j-1;
                            iy=(i-1)*n+kk-1;
                            a[ix]=a[ix]+d*a[iy];
                          }
                      }
                    e[j-1]=a[(kk-1)*n+j-1];
                  }
              }
            if (kk<=k)
              { for (i=kk; i<=m; i++)
                  { ix=(i-1)*m+kk-1; iy=(i-1)*n+kk-1;
                    u[ix]=a[iy];
                  }
              }
            if (kk<=l)
              { d=0.0;
                for (i=kk+1; i<=n; i++)
                  d=d+e[i-1]*e[i-1];
                e[kk-1]=sqrt(d);
                if (e[kk-1]!=0.0)
                  { if (e[kk]!=0.0)
                      { e[kk-1]=fabs(e[kk-1]);
                        if (e[kk]<0.0) e[kk-1]=-e[kk-1];
                      }
                    for (i=kk+1; i<=n; i++)
                      e[i-1]=e[i-1]/e[kk-1];
                    e[kk]=1.0+e[kk];
                  }
                e[kk-1]=-e[kk-1];
                if ((kk+1<=m)&&(e[kk-1]!=0.0))
                  { for (i=kk+1; i<=m; i++) w[i-1]=0.0;
                    for (j=kk+1; j<=n; j++)
                      for (i=kk+1; i<=m; i++)
                        w[i-1]=w[i-1]+e[j-1]*a[(i-1)*n+j-1];
                    for (j=kk+1; j<=n; j++)
                      for (i=kk+1; i<=m; i++)
                        { ix=(i-1)*n+j-1;
                          a[ix]=a[ix]-w[i-1]*e[j-1]/e[kk];
                        }
                  }
                for (i=kk+1; i<=n; i++)
                  v[(i-1)*n+kk-1]=e[i-1];
              }
          }
      }
    mm=n;
    if (m+1<n) mm=m+1;
    if (k<n) s[k]=a[k*n+k];
    if (m<mm) s[mm-1]=0.0;
    if (l+1<mm) e[l]=a[l*n+mm-1];
    e[mm-1]=0.0;
    nn=m;
    if (m>n) nn=n;
    if (nn>=k+1)
      { for (j=k+1; j<=nn; j++)
          { for (i=1; i<=m; i++)
              u[(i-1)*m+j-1]=0.0;
            u[(j-1)*m+j-1]=1.0;
          }
      }
    if (k>=1)
      { for (ll=1; ll<=k; ll++)
          { kk=k-ll+1; iz=(kk-1)*m+kk-1;
            if (s[kk-1]!=0.0)
              { if (nn>=kk+1)
                  for (j=kk+1; j<=nn; j++)
                    { d=0.0;
                      for (i=kk; i<=m; i++)
                        { ix=(i-1)*m+kk-1;
                          iy=(i-1)*m+j-1;
                          d=d+u[ix]*u[iy]/u[iz];
                        }
                      d=-d;
                      for (i=kk; i<=m; i++)
                        { ix=(i-1)*m+j-1;
                          iy=(i-1)*m+kk-1;
                          u[ix]=u[ix]+d*u[iy];
                        }
                    }
                  for (i=kk; i<=m; i++)
                    { ix=(i-1)*m+kk-1; u[ix]=-u[ix];}
                  u[iz]=1.0+u[iz];
                  if (kk-1>=1)
                    for (i=1; i<=kk-1; i++)
                      u[(i-1)*m+kk-1]=0.0;
              }
            else
              { for (i=1; i<=m; i++)
                  u[(i-1)*m+kk-1]=0.0;
                u[(kk-1)*m+kk-1]=1.0;
              }
          }
      }
    for (ll=1; ll<=n; ll++)
      { kk=n-ll+1; iz=kk*n+kk-1;
        if ((kk<=l)&&(e[kk-1]!=0.0))
          { for (j=kk+1; j<=n; j++)
              { d=0.0;
                for (i=kk+1; i<=n; i++)
                  { ix=(i-1)*n+kk-1; iy=(i-1)*n+j-1;
                    d=d+v[ix]*v[iy]/v[iz];
                  }
                d=-d;
                for (i=kk+1; i<=n; i++)
                  { ix=(i-1)*n+j-1; iy=(i-1)*n+kk-1;
                    v[ix]=v[ix]+d*v[iy];
                  }
              }
          }
        for (i=1; i<=n; i++)
          v[(i-1)*n+kk-1]=0.0;
        v[iz-n]=1.0;
      }
    for (i=1; i<=m; i++)
    for (j=1; j<=n; j++)
      a[(i-1)*n+j-1]=0.0;
    m1=mm; it=60;
    while (1==1)
      { if (mm==0)
          { ppp(a,e,s,v,m,n);
            free(s); free(e); free(w); return(1);
          }
        if (it==0)
          { ppp(a,e,s,v,m,n);
            free(s); free(e); free(w); return(-1);
          }
        kk=mm-1;
	while ((kk!=0)&&(fabs(e[kk-1])!=0.0))
          { d=fabs(s[kk-1])+fabs(s[kk]);
            dd=fabs(e[kk-1]);
            if (dd>eps*d) kk=kk-1;
            else e[kk-1]=0.0;
          }
        if (kk==mm-1)
          { kk=kk+1;
            if (s[kk-1]<0.0)
              { s[kk-1]=-s[kk-1];
                for (i=1; i<=n; i++)
                  { ix=(i-1)*n+kk-1; v[ix]=-v[ix];}
              }
            while ((kk!=m1)&&(s[kk-1]<s[kk]))
              { d=s[kk-1]; s[kk-1]=s[kk]; s[kk]=d;
                if (kk<n)
                  for (i=1; i<=n; i++)
                    { ix=(i-1)*n+kk-1; iy=(i-1)*n+kk;
                      d=v[ix]; v[ix]=v[iy]; v[iy]=d;
                    }
                if (kk<m)
                  for (i=1; i<=m; i++)
                    { ix=(i-1)*m+kk-1; iy=(i-1)*m+kk;
                      d=u[ix]; u[ix]=u[iy]; u[iy]=d;
                    }
                kk=kk+1;
              }
            it=60;
            mm=mm-1;
          }
        else
          { ks=mm;
            while ((ks>kk)&&(fabs(s[ks-1])!=0.0))
              { d=0.0;
                if (ks!=mm) d=d+fabs(e[ks-1]);
                if (ks!=kk+1) d=d+fabs(e[ks-2]);
                dd=fabs(s[ks-1]);
                if (dd>eps*d) ks=ks-1;
                else s[ks-1]=0.0;
              }
            if (ks==kk)
              { kk=kk+1;
                d=fabs(s[mm-1]);
                t=fabs(s[mm-2]);
                if (t>d) d=t;
                t=fabs(e[mm-2]);
                if (t>d) d=t;
                t=fabs(s[kk-1]);
                if (t>d) d=t;
                t=fabs(e[kk-1]);
                if (t>d) d=t;
                sm=s[mm-1]/d; sm1=s[mm-2]/d;
                em1=e[mm-2]/d;
                sk=s[kk-1]/d; ek=e[kk-1]/d;
                b=((sm1+sm)*(sm1-sm)+em1*em1)/2.0;
                c=sm*em1; c=c*c; shh=0.0;
                if ((b!=0.0)||(c!=0.0))
                  { shh=sqrt(b*b+c);
                    if (b<0.0) shh=-shh;
                    shh=c/(b+shh);
                  }
                fg[0]=(sk+sm)*(sk-sm)-shh;
                fg[1]=sk*ek;
                for (i=kk; i<=mm-1; i++)
                  { sss(fg,cs);
                    if (i!=kk) e[i-2]=fg[0];
                    fg[0]=cs[0]*s[i-1]+cs[1]*e[i-1];
                    e[i-1]=cs[0]*e[i-1]-cs[1]*s[i-1];
                    fg[1]=cs[1]*s[i];
                    s[i]=cs[0]*s[i];
                    if ((cs[0]!=1.0)||(cs[1]!=0.0))
                      for (j=1; j<=n; j++)
                        { ix=(j-1)*n+i-1;
                          iy=(j-1)*n+i;
                          d=cs[0]*v[ix]+cs[1]*v[iy];
                          v[iy]=-cs[1]*v[ix]+cs[0]*v[iy];
                          v[ix]=d;
                        }
                    sss(fg,cs);
                    s[i-1]=fg[0];
                    fg[0]=cs[0]*e[i-1]+cs[1]*s[i];
                    s[i]=-cs[1]*e[i-1]+cs[0]*s[i];
                    fg[1]=cs[1]*e[i];
                    e[i]=cs[0]*e[i];
                    if (i<m)
                      if ((cs[0]!=1.0)||(cs[1]!=0.0))
                        for (j=1; j<=m; j++)
                          { ix=(j-1)*m+i-1;
                            iy=(j-1)*m+i;
                            d=cs[0]*u[ix]+cs[1]*u[iy];
                            u[iy]=-cs[1]*u[ix]+cs[0]*u[iy];
                            u[ix]=d;
                          }
                  }
                e[mm-2]=fg[0];
                it=it-1;
              }
            else
              { if (ks==mm)
                  { kk=kk+1;
                    fg[1]=e[mm-2]; e[mm-2]=0.0;
                    for (ll=kk; ll<=mm-1; ll++)
                      { i=mm+kk-ll-1;
                        fg[0]=s[i-1];
                        sss(fg,cs);
                        s[i-1]=fg[0];
                        if (i!=kk)
                          { fg[1]=-cs[1]*e[i-2];
                            e[i-2]=cs[0]*e[i-2];
                          }
                        if ((cs[0]!=1.0)||(cs[1]!=0.0))
                          for (j=1; j<=n; j++)
                            { ix=(j-1)*n+i-1;
                              iy=(j-1)*n+mm-1;
                              d=cs[0]*v[ix]+cs[1]*v[iy];
                              v[iy]=-cs[1]*v[ix]+cs[0]*v[iy];
                              v[ix]=d;
                            }
                      }
                  }
                else
                  { kk=ks+1;
                    fg[1]=e[kk-2];
                    e[kk-2]=0.0;
                    for (i=kk; i<=mm; i++)
                      { fg[0]=s[i-1];
                        sss(fg,cs);
                        s[i-1]=fg[0];
                        fg[1]=-cs[1]*e[i-1];
                        e[i-1]=cs[0]*e[i-1];
                        if ((cs[0]!=1.0)||(cs[1]!=0.0))
                          for (j=1; j<=m; j++)
                            { ix=(j-1)*m+i-1;
                              iy=(j-1)*m+kk-2;
                              d=cs[0]*u[ix]+cs[1]*u[iy];
                              u[iy]=-cs[1]*u[ix]+cs[0]*u[iy];
                              u[ix]=d;
                            }
                      }
                  }
              }
          }
      }
    return(1);
  }

  //static void ppp(a,e,s,v,m,n)
  //int m,n;
 // double a[],e[],s[],v[];
 static void ppp(double a[],double e[],double s[],double v[],int m,int n)
  { int i,j,p,q;
    double d;
    if (m>=n) i=n;
    else i=m;
    for (j=1; j<=i-1; j++)
      { a[(j-1)*n+j-1]=s[j-1];
        a[(j-1)*n+j]=e[j-1];
      }
    a[(i-1)*n+i-1]=s[i-1];
    if (m<n) a[(i-1)*n+i]=e[i-1];
    for (i=1; i<=n-1; i++)
    for (j=i+1; j<=n; j++)
      { p=(i-1)*n+j-1; q=(j-1)*n+i-1;
        d=v[p]; v[p]=v[q]; v[q]=d;
      }
    return;
  }
static void sss(double fg[],double cs[])
  //static void sss(fg,cs)
 // double cs[2],fg[2];
  { double r,d;
    if ((fabs(fg[0])+fabs(fg[1]))==0.0)
      { cs[0]=1.0; cs[1]=0.0; d=0.0;}
    else 
      { d=sqrt(fg[0]*fg[0]+fg[1]*fg[1]);
        if (fabs(fg[0])>fabs(fg[1]))
          { d=fabs(d);
            if (fg[0]<0.0) d=-d;
          }
        if (fabs(fg[1])>=fabs(fg[0]))
          { d=fabs(d);
            if (fg[1]<0.0) d=-d;
          }
        cs[0]=fg[0]/d; cs[1]=fg[1]/d;
      }
    r=1.0;
    if (fabs(fg[0])>fabs(fg[1])) r=cs[1];
    else
      if (cs[0]!=0.0) r=1.0/cs[0];
    fg[0]=d; fg[1]=r;
    return;
  }
int ginv(double a[],int m,int n,double aa[],double eps,double u[],double v[],int ka)
 //int ginv(a,m,n,aa,eps,u,v,ka)
 // int m,n,ka;
 // double a[],aa[],u[],v[],eps;
  { int i,j,k,l,t,p,q,f;
    i=muav(a,m,n,u,v,eps,ka);
    if (i<0) return(-1);
    j=n;
    if (m<n) j=m;
    j=j-1;
    k=0;
    while ((k<=j)&&(a[k*n+k]!=0.0)) k=k+1;
    k=k-1;
    for (i=0; i<=n-1; i++)
    for (j=0; j<=m-1; j++)
      { t=i*m+j; aa[t]=0.0;
        for (l=0; l<=k; l++)
          { f=l*n+i; p=j*m+l; q=l*n+l;
            aa[t]=aa[t]+v[f]*u[p]/a[q];
          }
      }
    return(1);
  }
int gmiv(double a[],int m,int n,double b[],double x[],double aa[],double eps,double u[],double v[],int ka)
//int gmiv(a,m,n,b,x,aa,eps,u,v,ka)
 // int m,n,ka;
 // double a[],b[],x[],aa[],u[],v[],eps;
  { int i,j;
    int ginv(double [],int,int,double [],double,double [],double [],int);
    i=ginv(a,m,n,aa,eps,u,v,ka);
    if (i<0) return(-1);
    for (i=0; i<=n-1; i++)
    { 
		x[i]=0.0;
        for (j=0; j<=m-1; j++)
			x[i]=x[i]+aa[i*m+j]*b[j];
    }
    return(1);
  }

/************************非线性方程组参数优化---dyd------------******/
doublereal enorm_(integer *n, doublereal *x)
{

    static doublereal one = 1.;
    static doublereal zero = 0.;
    static doublereal rdwarf = 3.834e-20;
    static doublereal rgiant = 1.304e19;

    integer i__1;
    doublereal ret_val = 0.0, d__1 = 0.0;


    static doublereal xabs, x1max, x3max;
    static integer i;
    static doublereal s1, s2, s3, agiant, floatn;


    --x;

    s1 = zero;
    s2 = zero;
    s3 = zero;
    x1max = zero;
    x3max = zero;
    floatn = (doublereal) (*n);
    agiant = rgiant / floatn;
    i__1 = *n;
    for (i = 1; i <= i__1; ++i) {
	xabs = (d__1 = x[i], fabs(d__1));
	if (xabs > rdwarf && xabs < agiant) {
	    goto L70;
	}
	if (xabs <= rdwarf) {
	    goto L30;
	}


	if (xabs <= x1max) {
	    goto L10;
	}
	d__1 = x1max / xabs;
	s1 = one + s1 * (d__1 * d__1);
	x1max = xabs;
	goto L20;
L10:
	d__1 = xabs / x1max;
	s1 += d__1 * d__1;
L20:
	goto L60;
L30:


	if (xabs <= x3max) {
	    goto L40;
	}
	d__1 = x3max / xabs;
	s3 = one + s3 * (d__1 * d__1);
	x3max = xabs;
	goto L50;
L40:
	if (xabs != zero) {
	    d__1 = xabs / x3max;
	    s3 += d__1 * d__1;
	}
L50:
L60:
	goto L80;
L70:


	d__1 = xabs;
	s2 += d__1 * d__1;
L80:
	;
    }

    if (s1 == zero) {
	goto L100;
    }
    ret_val = x1max * sqrt(s1 + s2 / x1max / x1max);
    goto L130;
L100:
    if (s2 == zero) {
	goto L110;
    }
    if (s2 >= x3max) {
	d__1 = x3max * s3;
	ret_val = sqrt(s2 * (one + x3max / s2 * d__1));
    }
    if (s2 < x3max) {
	ret_val = sqrt(x3max * (s2 / x3max + x3max * s3));
    }
    goto L120;
L110:
    ret_val = x3max * sqrt(s3);
L120:
L130:
    return ret_val;

}

int qrsolv_(integer *n, doublereal *r, integer *ldr, integer *ipvt, 
	doublereal *diag, doublereal *qtb, doublereal *x, 
	doublereal *sdiag, doublereal *wa)
{
	
    static doublereal p5 = .5;
    static doublereal p25 = .25;
    static doublereal zero = 0.;

    integer r_dim1, r_offset, i__1, i__2, i__3;
    doublereal d__1, d__2;

    static doublereal temp;
    static integer i, j, k, l;
    static doublereal cotan;
    static integer nsing;
    static doublereal qtbpj;
    static integer jp1, kp1;
    static doublereal tan_, cos_, sin_, sum;

    --wa;
    --sdiag;
    --x;
    --qtb;
    --diag;
    --ipvt;
    r_dim1 = *ldr;
    r_offset = r_dim1 + 1;
    r -= r_offset;

    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	i__2 = *n;
	for (i = j; i <= i__2; ++i) {
	    r[i + j * r_dim1] = r[j + i * r_dim1];
	}
	x[j] = r[j + j * r_dim1];
	wa[j] = qtb[j];

    }

    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {

	l = ipvt[j];
	if (diag[l] == zero) {
	    goto L90;
	}
	i__2 = *n;
	for (k = j; k <= i__2; ++k) {
	    sdiag[k] = zero;
	}
	sdiag[j] = diag[l];

	qtbpj = zero;
	i__2 = *n;
	for (k = j; k <= i__2; ++k) {

	    if (sdiag[k] == zero) {
		goto L70;
	    }
	    if ((d__1 = r[k + k * r_dim1], fabs(d__1)) >= (d__2 = sdiag[k], 
		    fabs(d__2))) {
		goto L40;
	    }
	    cotan = r[k + k * r_dim1] / sdiag[k];
	    d__1 = cotan;
	    sin_ = p5 / sqrt(p25 + p25 * (d__1 * d__1));
	    cos_ = sin_ * cotan;
	    goto L50;
L40:
	    tan_ = sdiag[k] / r[k + k * r_dim1];
	    d__1 = tan_;
	    cos_ = p5 / sqrt(p25 + p25 * (d__1 * d__1));
	    sin_ = cos_ * tan_;
L50:


	    r[k + k * r_dim1] = cos_ * r[k + k * r_dim1] + sin_ * sdiag[k];
	    temp = cos_ * wa[k] + sin_ * qtbpj;
	    qtbpj = -sin_ * wa[k] + cos_ * qtbpj;
	    wa[k] = temp;

	    kp1 = k + 1;
	    if (*n < kp1) {
		goto L70;
	    }
	    i__3 = *n;
	    for (i = kp1; i <= i__3; ++i) {
		temp = cos_ * r[i + k * r_dim1] + sin_ * sdiag[i];
		sdiag[i] = -sin_ * r[i + k * r_dim1] + cos_ * sdiag[i];
		r[i + k * r_dim1] = temp;
	    }
L70:
	    ;
	}
L90:

	sdiag[j] = r[j + j * r_dim1];
	r[j + j * r_dim1] = x[j];
    }

    nsing = *n;
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	if (sdiag[j] == zero && nsing == *n) {
	    nsing = j - 1;
	}
	if (nsing < *n) {
	    wa[j] = zero;
	}
    }
    if (nsing < 1) {
	goto L150;
    }
    i__1 = nsing;
    for (k = 1; k <= i__1; ++k) {
	j = nsing - k + 1;
	sum = zero;
	jp1 = j + 1;
	if (nsing < jp1) {
	    goto L130;
	}
	i__2 = nsing;
	for (i = jp1; i <= i__2; ++i) {
	    sum += r[i + j * r_dim1] * wa[i];
	}
L130:
	wa[j] = (wa[j] - sum) / sdiag[j];
    }
L150:


    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	l = ipvt[j];
	x[l] = wa[j];

    }
    return 0;

}

doublereal dpmpar_(integer *i)
{

    static struct 
	{
		integer e_1[6];
		doublereal fill_2[1];
		doublereal e_3;
	} equiv_2 = { 1018167296, 0, 1048576, 0, 2146435071, -1, {0}, 0. };


    doublereal ret_val;

#define dmach ((doublereal *)&equiv_2)
#define minmag ((integer *)&equiv_2 + 2)
#define maxmag ((integer *)&equiv_2 + 4)
#define mcheps ((integer *)&equiv_2)


    ret_val = dmach[*i - 1];

#undef mcheps
#undef maxmag
#undef minmag
#undef dmach

    return ret_val;
}

int qrfac_(integer *m,integer *n, doublereal *a, integer *lda, 
		   logical *pivot, integer *ipvt, integer *lipvt, doublereal *rdiag, 
		   doublereal *acnorm, doublereal *wa)
{

    static doublereal one = 1.;
    static doublereal p05 = .05;
    static doublereal zero = 0.;

    integer a_dim1, a_offset, i__1, i__2, i__3;
    doublereal d__1, d__2, d__3;

    static integer kmax;
    static doublereal temp;
    static integer i, j, k, minmn;
    static doublereal epsmch;
    static doublereal ajnorm;
    static integer jp1;
    static doublereal sum;

    --wa;
    --acnorm;
    --rdiag;
    --ipvt;
    a_dim1 = *lda;
    a_offset = a_dim1 + 1;
    a -= a_offset;



    epsmch = dpmpar_(&c__1);



    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	acnorm[j] = enorm_(m, &a[j * a_dim1 + 1]);
	rdiag[j] = acnorm[j];
	wa[j] = rdiag[j];
	if (*pivot) {
	    ipvt[j] = j;
	}
    }


    minmn = min(*m,*n);
    i__1 = minmn;
    for (j = 1; j <= i__1; ++j) {
	if (! (*pivot)) {
	    goto L40;
	}



	kmax = j;
	i__2 = *n;
	for (k = j; k <= i__2; ++k) {
	    if (rdiag[k] > rdiag[kmax]) {
		kmax = k;
	    }
	}
	if (kmax == j) {
	    goto L40;
	}
	i__2 = *m;
	for (i = 1; i <= i__2; ++i) {
	    temp = a[i + j * a_dim1];
	    a[i + j * a_dim1] = a[i + kmax * a_dim1];
	    a[i + kmax * a_dim1] = temp;
	}
	rdiag[kmax] = rdiag[j];
	wa[kmax] = wa[j];
	k = ipvt[j];
	ipvt[j] = ipvt[kmax];
	ipvt[kmax] = k;
L40:


	i__2 = *m - j + 1;
	ajnorm = enorm_(&i__2, &a[j + j * a_dim1]);
	if (ajnorm == zero) {
	    goto L100;
	}
	if (a[j + j * a_dim1] < zero) {
	    ajnorm = -ajnorm;
	}
	i__2 = *m;
	for (i = j; i <= i__2; ++i) {
	    a[i + j * a_dim1] /= ajnorm;
	}
	a[j + j * a_dim1] += one;

	jp1 = j + 1;
	if (*n < jp1) {
	    goto L100;
	}
	i__2 = *n;
	for (k = jp1; k <= i__2; ++k) {
	    sum = zero;
	    i__3 = *m;
	    for (i = j; i <= i__3; ++i) {
		sum += a[i + j * a_dim1] * a[i + k * a_dim1];
	    }
	    temp = sum / a[j + j * a_dim1];
	    i__3 = *m;
	    for (i = j; i <= i__3; ++i) {
		a[i + k * a_dim1] -= temp * a[i + j * a_dim1];
	    }
	    if (! (*pivot) || rdiag[k] == zero) {
		goto L80;
	    }
	    temp = a[j + k * a_dim1] / rdiag[k];
	    d__3 = temp;
	    d__1 = zero, d__2 = one - d__3 * d__3;
	    rdiag[k] *= sqrt((max(d__1,d__2)));
	    d__1 = rdiag[k] / wa[k];
	    if (p05 * (d__1 * d__1) > epsmch) {
		goto L80;
	    }
	    i__3 = *m - j;
	    rdiag[k] = enorm_(&i__3, &a[jp1 + k * a_dim1]);
	    wa[k] = rdiag[k];
L80:
	;
	}
L100:
	rdiag[j] = -ajnorm;
    }
    return 0;
}

int lmpar_(integer *n,doublereal * r, integer *ldr, integer *ipvt, 
		   doublereal *diag, doublereal *qtb, doublereal *delta, 
		   doublereal *par,doublereal * x, doublereal *sdiag, doublereal *wa1, 
		   doublereal *wa2)
{

    static doublereal p1 = .1;
    static doublereal p001 = .001;
    static doublereal zero = 0.;

 
    integer r_dim1, r_offset, i__1, i__2;
    doublereal d__1, d__2;

    static doublereal parc, parl;
    static integer iter;
    static doublereal temp, paru;
    static integer i, j, k, l;
    static doublereal dwarf;
    static integer nsing;

    static doublereal gnorm, fp;
    static doublereal dxnorm;
    static integer jm1, jp1;
    static doublereal sum;


    --wa2;
    --wa1;
    --sdiag;
    --x;
    --qtb;
    --diag;
    --ipvt;
    r_dim1 = *ldr;
    r_offset = r_dim1 + 1;
    r -= r_offset;


    dwarf = dpmpar_(&c__2);


    nsing = *n;
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa1[j] = qtb[j];
	if (r[j + j * r_dim1] == zero && nsing == *n) {
	    nsing = j - 1;
	}
	if (nsing < *n) {
	    wa1[j] = zero;
	}

    }
    if (nsing < 1) {
	goto L50;
    }
    i__1 = nsing;
    for (k = 1; k <= i__1; ++k) {
	j = nsing - k + 1;
	wa1[j] /= r[j + j * r_dim1];
	temp = wa1[j];
	jm1 = j - 1;
	if (jm1 < 1) {
	    goto L30;
	}
	i__2 = jm1;
	for (i = 1; i <= i__2; ++i) {
	    wa1[i] -= r[i + j * r_dim1] * temp;

	}
L30:

	;
    }
L50:
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	l = ipvt[j];
	x[l] = wa1[j];

    }


    iter = 0;
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa2[j] = diag[j] * x[j];

    }
    dxnorm = enorm_(n, &wa2[1]);
    fp = dxnorm - *delta;
    if (fp <= p1 * *delta) {
	goto L220;
    }



    parl = zero;
    if (nsing < *n) {
	goto L120;
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	l = ipvt[j];
	wa1[j] = diag[l] * (wa2[l] / dxnorm);

    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	sum = zero;
	jm1 = j - 1;
	if (jm1 < 1) {
	    goto L100;
	}
	i__2 = jm1;
	for (i = 1; i <= i__2; ++i) {
	    sum += r[i + j * r_dim1] * wa1[i];

	}
L100:
	wa1[j] = (wa1[j] - sum) / r[j + j * r_dim1];

    }
    temp = enorm_(n, &wa1[1]);
    parl = fp / *delta / temp / temp;
L120:



    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	sum = zero;
	i__2 = j;
	for (i = 1; i <= i__2; ++i) {
	    sum += r[i + j * r_dim1] * qtb[i];

	}
	l = ipvt[j];
	wa1[j] = sum / diag[l];

    }
    gnorm = enorm_(n, &wa1[1]);
    paru = gnorm / *delta;
    if (paru == zero) {
	paru = dwarf / min(*delta,p1);
    }



    *par = max(*par,parl);
    *par = min(*par,paru);
    if (*par == zero) {
	*par = gnorm / dxnorm;
    }



L150:
    ++iter;



    if (*par == zero) {

	d__1 = dwarf, d__2 = p001 * paru;
	*par = max(d__1,d__2);
    }
    temp = sqrt(*par);
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa1[j] = temp * diag[j];

    }
    qrsolv_(n, &r[r_offset], ldr, &ipvt[1], &wa1[1], &qtb[1], &x[1], &sdiag[1]
	    , &wa2[1]);
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa2[j] = diag[j] * x[j];
    }
    dxnorm = enorm_(n, &wa2[1]);
    temp = fp;
    fp = dxnorm - *delta;

    if (fabs(fp) <= p1 * *delta || parl == zero && fp <= temp && temp < zero ||
	     iter == 10) {
	goto L220;
    }


    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	l = ipvt[j];
	wa1[j] = diag[l] * (wa2[l] / dxnorm);
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa1[j] /= sdiag[j];
	temp = wa1[j];
	jp1 = j + 1;
	if (*n < jp1) {
	    goto L200;
	}
	i__2 = *n;
	for (i = jp1; i <= i__2; ++i) {
	    wa1[i] -= r[i + j * r_dim1] * temp;
	}
L200:
	;
    }
    temp = enorm_(n, &wa1[1]);
    parc = fp / *delta / temp / temp;

    if (fp > zero) {
	parl = max(parl,*par);
    }
    if (fp < zero) {
	paru = min(paru,*par);
    }



    d__1 = parl, d__2 = *par + parc;
    *par = max(d__1,d__2);


    goto L150;
L220:

    if (iter == 0) {
	*par = zero;
    }
    return 0;

}

int fdjac2_(void (*fcn) (integer *,integer *,doublereal *,doublereal *,integer *),
			integer * m, integer *n, doublereal *x, 
			doublereal *fvec, doublereal *fjac, integer *ldfjac, 
			integer *iflag, doublereal *epsfcn, doublereal *wa)
{

    static doublereal zero = 0.;

    integer fjac_dim1, fjac_offset, i__1, i__2;


    static doublereal temp, h;
    static integer i, j;
    static doublereal epsmch;
    static doublereal eps;

    --wa;
    fjac_dim1 = *ldfjac;
    fjac_offset = fjac_dim1 + 1;
    fjac -= fjac_offset;
    --fvec;
    --x;

    epsmch = dpmpar_(&c__1);

    eps = sqrt((max(*epsfcn,epsmch)));
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	temp = x[j];
	h = eps * fabs(temp);
	if (h == zero) {
	    h = eps;
	}
	x[j] = temp + h;
	(*fcn)(m, n, &x[1], &wa[1], iflag);
	if (*iflag < 0) {
	    goto L30;
	}
	x[j] = temp;
	i__2 = *m;
	for (i = 1; i <= i__2; ++i) {
	    fjac[i + j * fjac_dim1] = (wa[i] - fvec[i]) / h;

	}

    }
L30:
    return 0;
}

int lmdif_(void (*fcn) (integer *,integer *,doublereal *,doublereal *,integer *), integer *m, 
		   integer *n,  doublereal *x, doublereal *fvec,doublereal *ftol, doublereal *xtol, 
		   doublereal *gtol, integer *maxfev, doublereal *epsfcn, doublereal *diag, integer *mode,
		   doublereal *factor, integer *nprint, integer *info, integer *nfev, doublereal *fjac, 
		   integer *ldfjac, integer *ipvt, doublereal *qtf,doublereal * wa1,doublereal * wa2, 
		   doublereal *wa3,doublereal *wa4)
{
	
    static doublereal one = 1.;
    static doublereal p1 = .1;
    static doublereal p5 = .5;
    static doublereal p25 = .25;
    static doublereal p75 = .75;
    static doublereal p0001 = 1e-4;
    static doublereal zero = 0.;


    integer fjac_dim1, fjac_offset, i__1, i__2;
    doublereal d__1, d__2, d__3;

    static integer iter;
    static doublereal temp, temp1, temp2;
    static integer i, j, l, iflag;
    static doublereal delta;
    static doublereal ratio;
    static doublereal fnorm, gnorm;
    static doublereal pnorm, xnorm, fnorm1, actred, dirder, epsmch, prered;
    static doublereal par, sum;


    --wa4;
    --wa3;
    --wa2;
    --wa1;
    --qtf;
    --ipvt;
    fjac_dim1 = *ldfjac;
    fjac_offset = fjac_dim1 + 1;
    fjac -= fjac_offset;
    --diag;
    --fvec;
    --x;


    epsmch = dpmpar_(&c__1);

    *info = 0;
    iflag = 0;
    *nfev = 0;


    if (*n <= 0 || *m < *n || *ldfjac < *m || *ftol < zero || *xtol < zero || 
	    *gtol < zero || *maxfev <= 0 || *factor <= zero) 
	{
		goto L300;
    }
    if (*mode != 2) 
	{
		goto L20;
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) 
	{
		if (diag[j] <= zero) 
		{
			goto L300;
		}
    }
L20:

    iflag = 1;
    (*fcn)(m, n, &x[1], &fvec[1], &iflag);
    *nfev = 1;
    if (iflag < 0) {
	goto L300;
    }
    fnorm = enorm_(m, &fvec[1]);


    par = zero;
    iter = 1;


L30:

    iflag = 2;
    fdjac2_(fcn, m, n, &x[1], &fvec[1], &fjac[fjac_offset], ldfjac, &iflag, 
	    epsfcn, &wa4[1]);
    *nfev += *n;
    if (iflag < 0) {
	goto L300;
    }


    if (*nprint <= 0) {
	goto L40;
    }
    iflag = 0;
    if ((iter - 1) % *nprint == 0) {
	(*fcn)(m, n, &x[1], &fvec[1], &iflag);
    }
    if (iflag < 0) {
	goto L300;
    }
L40:

    qrfac_(m, n, &fjac[fjac_offset], ldfjac, &c__1, &ipvt[1], n, &wa1[1], &
	    wa2[1], &wa3[1]);


    if (iter != 1) {
	goto L80;
    }
    if (*mode == 2) {
	goto L60;
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	diag[j] = wa2[j];
	if (wa2[j] == zero) {
	    diag[j] = one;
	}
    }
L60:

    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa3[j] = diag[j] * x[j];

    }
    xnorm = enorm_(n, &wa3[1]);
    delta = *factor * xnorm;
    if (delta == zero) {
	delta = *factor;
    }
L80:

    i__1 = *m;
    for (i = 1; i <= i__1; ++i) {
	wa4[i] = fvec[i];
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	if (fjac[j + j * fjac_dim1] == zero) {
	    goto L120;
	}
	sum = zero;
	i__2 = *m;
	for (i = j; i <= i__2; ++i) {
	    sum += fjac[i + j * fjac_dim1] * wa4[i];
	}
	temp = -sum / fjac[j + j * fjac_dim1];
	i__2 = *m;
	for (i = j; i <= i__2; ++i) {
	    wa4[i] += fjac[i + j * fjac_dim1] * temp;
	}
L120:
	fjac[j + j * fjac_dim1] = wa1[j];
	qtf[j] = wa4[j];
    }

    gnorm = zero;
    if (fnorm == zero) {
	goto L170;
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	l = ipvt[j];
	if (wa2[l] == zero) {
	    goto L150;
	}
	sum = zero;
	i__2 = j;
	for (i = 1; i <= i__2; ++i) {
	    sum += fjac[i + j * fjac_dim1] * (qtf[i] / fnorm);
	}

	d__2 = gnorm, d__3 = (d__1 = sum / wa2[l], fabs(d__1));
	gnorm = max(d__2,d__3);
    }
L170:

    if (gnorm <= *gtol) {
	*info = 4;
    }
    if (*info != 0) {
	goto L300;
    }


    if (*mode == 2) {
	goto L190;
    }
    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	d__1 = diag[j], d__2 = wa2[j];
	diag[j] = max(d__1,d__2);
    }
L190:


L200:


    lmpar_(n, &fjac[fjac_offset], ldfjac, &ipvt[1], &diag[1], &qtf[1], &delta,
	     &par, &wa1[1], &wa2[1], &wa3[1], &wa4[1]);


    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa1[j] = -wa1[j];
	wa2[j] = x[j] + wa1[j];
	wa3[j] = diag[j] * wa1[j];
    }
    pnorm = enorm_(n, &wa3[1]);


    if (iter == 1) {
	delta = min(delta,pnorm);
    }


    iflag = 1;
    (*fcn)(m, n, &wa2[1], &wa4[1], &iflag);
    ++(*nfev);
    if (iflag < 0) {
	goto L300;
    }
    fnorm1 = enorm_(m, &wa4[1]);


    actred = -one;
    if (p1 * fnorm1 < fnorm) {
	d__1 = fnorm1 / fnorm;
	actred = one - d__1 * d__1;
    }

    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	wa3[j] = zero;
	l = ipvt[j];
	temp = wa1[l];
	i__2 = j;
	for (i = 1; i <= i__2; ++i) {
	    wa3[i] += fjac[i + j * fjac_dim1] * temp;
	}
    }
    temp1 = enorm_(n, &wa3[1]) / fnorm;
    temp2 = sqrt(par) * pnorm / fnorm;
    d__1 = temp1;
    d__2 = temp2;
    prered = d__1 * d__1 + d__2 * d__2 / p5;
    d__1 = temp1;
    d__2 = temp2;
    dirder = -(d__1 * d__1 + d__2 * d__2);

    ratio = zero;
    if (prered != zero) {
	ratio = actred / prered;
    }


    if (ratio > p25) {
	goto L240;
    }
    if (actred >= zero) {
	temp = p5;
    }
    if (actred < zero) {
	temp = p5 * dirder / (dirder + p5 * actred);
    }
    if (p1 * fnorm1 >= fnorm || temp < p1) {
	temp = p1;
    }

    d__1 = delta, d__2 = pnorm / p1;
    delta = temp * min(d__1,d__2);
    par /= temp;
    goto L260;
L240:
    if (par != zero && ratio < p75) {
	goto L250;
    }
    delta = pnorm / p5;
    par = p5 * par;
L250:
L260:


    if (ratio < p0001) {
	goto L290;
    }

    i__1 = *n;
    for (j = 1; j <= i__1; ++j) {
	x[j] = wa2[j];
	wa2[j] = diag[j] * x[j];
    }
    i__1 = *m;
    for (i = 1; i <= i__1; ++i) {
	fvec[i] = wa4[i];
    }
    xnorm = enorm_(n, &wa2[1]);
    fnorm = fnorm1;
    ++iter;
L290:


    if (fabs(actred) <= *ftol && prered <= *ftol && p5 * ratio <= one) {
	*info = 1;
    }
    if (delta <= *xtol * xnorm) {
	*info = 2;
    }
    if (fabs(actred) <= *ftol && prered <= *ftol && p5 * ratio <= one && *info 
	    == 2) {
	*info = 3;
    }
    if (*info != 0) {
	goto L300;
    }

    if (*nfev >= *maxfev) {
	*info = 5;
    }
    if (fabs(actred) <= epsmch && prered <= epsmch && p5 * ratio <= one) {
	*info = 6;
    }
    if (delta <= epsmch * xnorm) {
	*info = 7;
    }
    if (gnorm <= epsmch) {
	*info = 8;
    }
    if (*info != 0) {
	goto L300;
    }


    if (ratio < p0001) {
	goto L200;
    }


    goto L30;
L300:

    if (iflag < 0) {
	*info = iflag;
    }
    iflag = 0;
    if (*nprint > 0) {
	(*fcn)(m, n, &x[1], &fvec[1], &iflag);
	}
L150:
	; 
    return 0;
}

