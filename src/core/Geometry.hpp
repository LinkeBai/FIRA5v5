#pragma once
/// @file Geometry.hpp
/// @brief Analytical geometry library — pure C++ port of Geometry.h/.cpp.
///        Zero MFC/Win32 dependency.
/// @date 2026-07-06
///
/// Original source: FIRA/Geometry.h, FIRA/Geometry.cpp

#include "Types.hpp"

#include <vector>

namespace fira::geo {

// ═══════════════════════════════════════════════════════════════
//  Line equations
// ═══════════════════════════════════════════════════════════════

/// Build standard line equation a*x + b*y + c = 0 from two points.
/// Replaces: StdLineForm(), gmFormulate()
LineEquation lineFromTwoPoints(Vec2 p1, Vec2 p2);

/// Build line equation from point + angle (point-slope form).
/// Replaces: cn_PointSlopeLine(), StdLineForm(point, angle)
LineEquation lineFromPointAngle(Vec2 point, double angle);

/// Angle of a line relative to the X axis (radians).
/// Replaces: cn_LineAngle()
double lineAngle(const LineEquation& line);
double lineAngle(Vec2 a, Vec2 b);

/// Distance from point to line.
/// Replaces: cn_PointLineDist()
double pointToLineDist(Vec2 point, const LineEquation& line);
double pointToLineDist(Vec2 p, Vec2 lineA, Vec2 lineB);

/// Perpendicular line through a point.
/// Returns the foot of the perpendicular as well.
/// Replaces: cn_PointPerpendLine()
LineEquation perpendicularLine(Vec2 point, const LineEquation& line,
                               Vec2& footPoint);
LineEquation perpendicularLine(Vec2 point, Vec2 lineA, Vec2 lineB,
                               Vec2& footPoint);

/// Two lines parallel to a reference line at a given distance.
/// Replaces: cn_DistanceLines()
std::pair<LineEquation, LineEquation> parallelLines(
    const LineEquation& ref, double distance);

// ═══════════════════════════════════════════════════════════════
//  Intersections
// ═══════════════════════════════════════════════════════════════

/// Intersection of two lines.
/// Returns false if lines are parallel.
/// Replaces: cn_2LinesCrossPoint()
bool lineLineIntersection(const LineEquation& l1, const LineEquation& l2,
                          Vec2& result);
bool lineLineIntersection(Vec2 a1, Vec2 a2, Vec2 b1, Vec2 b2, Vec2& result);

/// Intersection of two line segments.
/// Replaces: cn_2SectionsCross()
bool segmentIntersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& result);

/// Intersection of line and circle.
/// Returns number of intersection points (0, 1, or 2).
/// Replaces: cn_LineCircleCross()
int lineCircleIntersection(const LineEquation& line, const Circle& circle,
                           Vec2& pt1, Vec2& pt2);
int lineCircleIntersection(Vec2 lineA, Vec2 lineB, const Circle& circle,
                           Vec2& pt1, Vec2& pt2);

/// Intersection of two circles.
/// Returns number of intersection points.
/// Replaces: cn_2CirclesCross()
int circleCircleIntersection(const Circle& c1, const Circle& c2,
                             Vec2& pt1, Vec2& pt2);

// ═══════════════════════════════════════════════════════════════
//  Distance utilities
// ═══════════════════════════════════════════════════════════════

/// Distance between two points.
/// Replaces: cn_2PointsDist(), distRobot2Pt()
inline double distance(Vec2 a, Vec2 b) { return a.distTo(b); }

// ═══════════════════════════════════════════════════════════════
//  Point-in-region tests
// ═══════════════════════════════════════════════════════════════

/// Test if a point lies on a line segment.
/// Replaces: cn_IsPointInSegment()
bool isPointInSegment(Vec2 pt, Vec2 segA, Vec2 segB);

/// Test if a point is inside a polygon.
/// Replaces: IsInObject(), cn_VectorRegion()
bool isPointInPolygon(Vec2 pt, const std::vector<Vec2>& polygon);

/// Test if a point is inside a vector wedge (angle region).
/// Replaces: IsInVectorRegion(), cn_VectorRegion()
bool isInVectorRegion(Vec2 a, Vec2 p1, Vec2 p2);

/// Test if a point is inside an arc.
/// Replaces: cn_IsPointInArc()
bool isPointInArc(Vec2 pt, const Circle& circle,
                  double startTheta, double deltaTheta);

/// Test if a point is inside a circle.
inline bool isPointInCircle(Vec2 pt, const Circle& c) {
    return pt.distTo({c.x, c.y}) <= c.r;
}

// ═══════════════════════════════════════════════════════════════
//  Point-on-line helpers
// ═══════════════════════════════════════════════════════════════

/// Find a point on a line at a specific distance from a reference point.
/// Replaces: cn_PointInLineSegment(), cn_PointDistanceInLine()
Vec2 pointOnLineAtDistance(Vec2 ref, Vec2 direction, double distance);

/// Check whether a point lies within a line segment's bounding box.
/// Replaces: cn_LineSegmentHoldin()
bool pointInSegmentBounds(Vec2 pt, Vec2 segA, Vec2 segB);

// ═══════════════════════════════════════════════════════════════
//  Coordinate transforms
// ═══════════════════════════════════════════════════════════════

/// Transform a world-coordinate point into a robot-centric frame.
/// Robot frame: origin at robot position, +Y = robot forward, +X = robot right.
/// Replaces: CoordinateTransform()
Vec2 worldToRobot(Vec2 worldPoint, const Pose2D& robot);

/// Transform a robot-centric point back to world coordinates.
Vec2 robotToWorld(Vec2 robotPoint, const Pose2D& robot);

// ═══════════════════════════════════════════════════════════════
//  Segment break (obstacle passage)
// ═══════════════════════════════════════════════════════════════

/// Break a line segment at a circular obstacle, returning the two
/// remaining free segments.
/// Replaces: cn_SegmentBreak()
int segmentBreak(const Segment& segment, Vec2 srcPoint, Vec2 obsPoint,
                 double radius, Segment& seg1, Segment& seg2);

// ═══════════════════════════════════════════════════════════════
//  Ball trajectory line
// ═══════════════════════════════════════════════════════════════

/// Refraction angle of a ball bouncing off a wall.
/// Replaces: cn_RefractAngle()
double refractAngle(Vec2 incidentA, Vec2 incidentB,
                    Vec2 wallC, Vec2 wallD);

/// Find point with equal parameter 'a' on a circle defined by two points.
/// Replaces: cn_2Points_a_equalPoint()
double equalAPoint(Vec2 a, Vec2 b, double param, Vec2& result);

/// Project + perpendicular foot computation.
/// Replaces: cn_2PointPerpendLine()
double pointPerpendLine(Vec2 a, Vec2 b, LineEquation& result,
                        Vec2& crossPoint);

// ═══════════════════════════════════════════════════════════════
//  Bezier curves (for path planning)
// ═══════════════════════════════════════════════════════════════

/// Linear Bezier (lerp).
std::vector<Vec2> bezier1(Vec2 p0, Vec2 p1, int numPoints);

/// Quadratic Bezier.
std::vector<Vec2> bezier2(Vec2 p0, Vec2 p1, Vec2 p2, int numPoints);

/// Cubic Bezier.
std::vector<Vec2> bezier3(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, int numPoints);

/// General Bezier through control points.
std::vector<Vec2> bezierN(Vec2 p0, const std::vector<Vec2>& control,
                          Vec2 pn, int numPoints);

// ═══════════════════════════════════════════════════════════════
//  Legacy: Levenberg-Marquardt nonlinear optimization
//  (ported from Fortran via F2C.H — kept for backward compat)
//  TODO: replace with ceres-solver or Eigen::LevenbergMarquardt
// ═══════════════════════════════════════════════════════════════

/// General matrix inversion via SVD.
/// Replaces: gmiv(), ginv()
int matrixInverseSVD(double a[], int m, int n,
                     double b[], double x[],
                     double aa[], double eps,
                     double u[], double v[], int ka);

/// LMDIF: Levenberg-Marquardt minimization (legacy Fortran).
/// Call signature matches the original Fortran interface.
int lmdif(void (*fcn)(int*, int*, double*, double*, int*),
          int* m, int* n, double* x, double* fvec,
          double* ftol, double* xtol, double* gtol,
          int* maxfev, double* epsfcn, double* diag,
          int* mode, double* factor, int* nprint,
          int* info, int* nfev,
          double* fjac, int* ldfjac, int* ipvt,
          double* qtf, double* wa1, double* wa2,
          double* wa3, double* wa4);

} // namespace fira::geo
