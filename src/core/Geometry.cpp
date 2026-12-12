/// @file Geometry.cpp
/// @brief Analytical geometry implementation — pure C++ port.
///        Zero MFC/Win32 dependency.
/// @date 2026-07-06
///
/// Original source: FIRA/Geometry.cpp (ported from MFC POINT/CPoint types)

#include "Geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

// Include legacy Fortran-to-C header for LMDIF
#include "f2c.h"

namespace fira::geo {

// ═══════════════════════════════════════════════════════════════
//  Line equations
// ═══════════════════════════════════════════════════════════════

LineEquation lineFromTwoPoints(Vec2 p1, Vec2 p2) {
    // a*x + b*y + c = 0
    double a = p2.y - p1.y;          // dy
    double b = p1.x - p2.x;          // -dx
    double c = p2.x * p1.y - p1.x * p2.y;  // x2*y1 - x1*y2
    return {a, b, c};
}

LineEquation lineFromPointAngle(Vec2 point, double angle) {
    // tan(angle) = dy/dx => sin/cos direction
    double dx = std::cos(angle);
    double dy = std::sin(angle);
    // Normal form: dy*x - dx*y + (dx*point.y - dy*point.x) = 0
    return {dy, -dx, dx * point.y - dy * point.x};
}

double lineAngle(const LineEquation& line) {
    // Angle of the line = atan2(-a, b) (normal vector angle + PI/2)
    return std::atan2(line.a, -line.b);
}

double lineAngle(Vec2 a, Vec2 b) {
    return std::atan2(b.y - a.y, b.x - a.x);
}

double pointToLineDist(Vec2 point, const LineEquation& line) {
    double numerator = std::abs(line.a * point.x + line.b * point.y + line.c);
    double denominator = std::sqrt(line.a * line.a + line.b * line.b);
    if (denominator < 1e-12) return 0.0;
    return numerator / denominator;
}

double pointToLineDist(Vec2 p, Vec2 lineA, Vec2 lineB) {
    auto l = lineFromTwoPoints(lineA, lineB);
    return pointToLineDist(p, l);
}

LineEquation perpendicularLine(Vec2 point, const LineEquation& line,
                               Vec2& footPoint) {
    // Perpendicular line: b*x - a*y + c' = 0
    // Foot point solves: original line crossed with perpendicular through point
    double a1 = line.a, b1 = line.b, c1 = line.c;
    double a2 = -line.b;                     // perpendicular slope
    double b2 = line.a;
    double c2 = -(a2 * point.x + b2 * point.y);

    // Intersection
    double det = a1 * b2 - a2 * b1;
    if (std::abs(det) < 1e-12) {
        footPoint = point;
        return LineEquation{};
    }
    footPoint.x = (b1 * c2 - b2 * c1) / det;
    footPoint.y = (c1 * a2 - c2 * a1) / det;

    return {a2, b2, c2};
}

LineEquation perpendicularLine(Vec2 point, Vec2 lineA, Vec2 lineB,
                               Vec2& footPoint) {
    auto l = lineFromTwoPoints(lineA, lineB);
    return perpendicularLine(point, l, footPoint);
}

std::pair<LineEquation, LineEquation> parallelLines(
    const LineEquation& ref, double distance) {
    // Two parallel lines offset by ±distance from ref
    double norm = std::sqrt(ref.a * ref.a + ref.b * ref.b);
    if (norm < 1e-12) return {};

    double offset = distance * norm;
    LineEquation l1 = ref; l1.c += offset;
    LineEquation l2 = ref; l2.c -= offset;
    return {l1, l2};
}

// ═══════════════════════════════════════════════════════════════
//  Intersections
// ═══════════════════════════════════════════════════════════════

bool lineLineIntersection(const LineEquation& l1, const LineEquation& l2,
                          Vec2& result) {
    double det = l1.a * l2.b - l2.a * l1.b;
    if (std::abs(det) < 1e-12) return false;
    result.x = (l1.b * l2.c - l2.b * l1.c) / det;
    result.y = (l1.c * l2.a - l2.c * l1.a) / det;
    return true;
}

bool lineLineIntersection(Vec2 a1, Vec2 a2, Vec2 b1, Vec2 b2, Vec2& result) {
    auto l1 = lineFromTwoPoints(a1, a2);
    auto l2 = lineFromTwoPoints(b1, b2);
    return lineLineIntersection(l1, l2, result);
}

bool segmentIntersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& result) {
    // Use cross product to check if segments actually intersect
    auto cross = [](Vec2 u, Vec2 v) { return u.cross(v); };

    Vec2 ab = b - a;
    Vec2 cd = d - c;
    Vec2 ac = c - a;

    double denom = cross(ab, cd);
    if (std::abs(denom) < 1e-12) return false;  // parallel

    double t = cross(ac, cd) / denom;
    double u = cross(ac, ab) / denom;

    if (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0) {
        result = a + ab * t;
        return true;
    }
    return false;
}

int lineCircleIntersection(const LineEquation& line, const Circle& circle,
                           Vec2& pt1, Vec2& pt2) {
    // Shift circle center to origin
    double cx = circle.x, cy = circle.y, r = circle.r;
    double c_shifted = line.c + line.a * cx + line.b * cy;

    double a = line.a, b = line.b;
    double a2b2 = a * a + b * b;
    double r2 = r * r;

    double disc = r2 * a2b2 - c_shifted * c_shifted;
    if (disc < -1e-10) return 0;  // no intersection
    if (disc < 1e-10) {
        // tangent
        disc = 0.0;
    }

    double sqrt_disc = std::sqrt(disc);
    double x0 = -a * c_shifted / a2b2;
    double y0 = -b * c_shifted / a2b2;

    if (disc == 0.0) {
        pt1.x = x0 + cx;
        pt1.y = y0 + cy;
        return 1;
    }

    double dx = b * sqrt_disc / a2b2;
    double dy = -a * sqrt_disc / a2b2;

    pt1.x = x0 + dx + cx;
    pt1.y = y0 + dy + cy;
    pt2.x = x0 - dx + cx;
    pt2.y = y0 - dy + cy;
    return 2;
}

int lineCircleIntersection(Vec2 lineA, Vec2 lineB, const Circle& circle,
                           Vec2& pt1, Vec2& pt2) {
    auto l = lineFromTwoPoints(lineA, lineB);
    return lineCircleIntersection(l, circle, pt1, pt2);
}

int circleCircleIntersection(const Circle& c1, const Circle& c2,
                             Vec2& pt1, Vec2& pt2) {
    double dx = c2.x - c1.x;
    double dy = c2.y - c1.y;
    double d = std::sqrt(dx * dx + dy * dy);

    if (d < 1e-10 && std::abs(c1.r - c2.r) < 1e-10) return -1; // coincident
    if (d > c1.r + c2.r + 1e-10) return 0;  // too far apart
    if (d < std::abs(c1.r - c2.r) - 1e-10) return 0; // one inside other

    double a = (c1.r * c1.r - c2.r * c2.r + d * d) / (2.0 * d);
    double h = std::sqrt(std::max(0.0, c1.r * c1.r - a * a));

    double px = c1.x + a * dx / d;
    double py = c1.y + a * dy / d;

    if (h < 1e-10) {
        pt1.x = px; pt1.y = py;
        return 1;
    }

    double rx = -dy * h / d;
    double ry =  dx * h / d;

    pt1.x = px + rx; pt1.y = py + ry;
    pt2.x = px - rx; pt2.y = py - ry;
    return 2;
}

// ═══════════════════════════════════════════════════════════════
//  Point-in-region tests
// ═══════════════════════════════════════════════════════════════

bool isPointInSegment(Vec2 pt, Vec2 segA, Vec2 segB) {
    // Check if pt lies on the line AND within the bounding box
    double cross = (pt.y - segA.y) * (segB.x - segA.x) -
                   (pt.x - segA.x) * (segB.y - segA.y);
    if (std::abs(cross) > 1e-10) return false;

    double minX = std::min(segA.x, segB.x);
    double maxX = std::max(segA.x, segB.x);
    double minY = std::min(segA.y, segB.y);
    double maxY = std::max(segA.y, segB.y);

    return pt.x >= minX - 1e-10 && pt.x <= maxX + 1e-10 &&
           pt.y >= minY - 1e-10 && pt.y <= maxY + 1e-10;
}

bool isPointInPolygon(Vec2 pt, const std::vector<Vec2>& polygon) {
    // Ray casting algorithm
    int n = static_cast<int>(polygon.size());
    if (n < 3) return false;

    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        double xi = polygon[i].x, yi = polygon[i].y;
        double xj = polygon[j].x, yj = polygon[j].y;

        if (((yi > pt.y) != (yj > pt.y)) &&
            (pt.x < (xj - xi) * (pt.y - yi) / (yj - yi) + xi)) {
            inside = !inside;
        }
    }
    return inside;
}

bool isInVectorRegion(Vec2 a, Vec2 p1, Vec2 p2) {
    // Check if vector A is within the sector bounded by P1 and P2
    double angleA = std::atan2(a.y, a.x);
    double angle1 = std::atan2(p1.y, p1.x);
    double angle2 = std::atan2(p2.y, p2.x);

    // Normalize all angles to [0, 2*PI)
    angleA = normalizeAngle2PI(angleA);
    angle1 = normalizeAngle2PI(angle1);
    angle2 = normalizeAngle2PI(angle2);

    if (angle1 <= angle2) {
        return angleA >= angle1 && angleA <= angle2;
    } else {
        return angleA >= angle1 || angleA <= angle2;
    }
}

bool isPointInArc(Vec2 pt, const Circle& circle,
                  double startTheta, double deltaTheta) {
    // Check distance from center
    double dx = pt.x - circle.x;
    double dy = pt.y - circle.y;
    double dist = std::sqrt(dx * dx + dy * dy);

    if (std::abs(dist - circle.r) > 1e-8) return false;

    // Check angle range
    double angle = normalizeAngle2PI(std::atan2(dy, dx));
    double start = normalizeAngle2PI(startTheta);
    double end   = normalizeAngle2PI(startTheta + deltaTheta);

    if (deltaTheta > 0) {
        if (start <= end) return angle >= start && angle <= end;
        else return angle >= start || angle <= end;
    } else {
        if (start >= end) return angle <= start && angle >= end;
        else return angle <= start || angle >= end;
    }
}

// ═══════════════════════════════════════════════════════════════
//  Point-on-line helpers
// ═══════════════════════════════════════════════════════════════

Vec2 pointOnLineAtDistance(Vec2 ref, Vec2 direction, double distance) {
    double len = direction.length();
    if (len < 1e-12) return ref;
    return ref + direction.normalized() * distance;
}

bool pointInSegmentBounds(Vec2 pt, Vec2 segA, Vec2 segB) {
    double minX = std::min(segA.x, segB.x);
    double maxX = std::max(segA.x, segB.x);
    double minY = std::min(segA.y, segB.y);
    double maxY = std::max(segA.y, segB.y);
    return pt.x >= minX && pt.x <= maxX && pt.y >= minY && pt.y <= maxY;
}

// ═══════════════════════════════════════════════════════════════
//  Coordinate transforms
// ═══════════════════════════════════════════════════════════════

Vec2 worldToRobot(Vec2 worldPoint, const Pose2D& robot) {
    double dx = worldPoint.x - robot.x;
    double dy = worldPoint.y - robot.y;
    double ct = std::cos(-robot.theta);
    double st = std::sin(-robot.theta);
    return {
        dx * ct - dy * st,   // robot-frame X (right)
        dx * st + dy * ct    // robot-frame Y (forward)
    };
}

Vec2 robotToWorld(Vec2 robotPoint, const Pose2D& robot) {
    double ct = std::cos(robot.theta);
    double st = std::sin(robot.theta);
    return {
        robot.x + robotPoint.x * ct - robotPoint.y * st,
        robot.y + robotPoint.x * st + robotPoint.y * ct
    };
}

// ═══════════════════════════════════════════════════════════════
//  Segment break
// ═══════════════════════════════════════════════════════════════

int segmentBreak(const Segment& segment, Vec2 srcPoint, Vec2 obsPoint,
                 double radius, Segment& seg1, Segment& seg2) {
    // Find intersection points of the segment's line with the obstacle circle
    Circle obsCircle{obsPoint.x, obsPoint.y, radius};
    Vec2 pt1, pt2;
    int n = lineCircleIntersection(segment.a, segment.b, obsCircle, pt1, pt2);

    if (n < 2) {
        // No break — segment is clear
        seg1 = segment;
        seg2 = Segment{};
        return 0;
    }

    // The two intersection points split the segment: [A -- pt1] [pt2 -- B]
    // (order depends on segment direction)
    if (distance(segment.a, pt1) < distance(segment.a, pt2)) {
        seg1 = {segment.a, pt1};
        seg2 = {pt2, segment.b};
    } else {
        seg1 = {segment.a, pt2};
        seg2 = {pt1, segment.b};
    }
    return 1;
}

// ═══════════════════════════════════════════════════════════════
//  Ball trajectory
// ═══════════════════════════════════════════════════════════════

double refractAngle(Vec2 incidentA, Vec2 incidentB, Vec2 wallC, Vec2 wallD) {
    // Compute reflection angle given incident direction and wall segment
    Vec2 incidentDir = (incidentB - incidentA).normalized();
    Vec2 wallDir = (wallD - wallC).normalized();

    // Wall normal (rotate 90 degrees)
    Vec2 wallNormal{-wallDir.y, wallDir.x};

    // Reflect: R = I - 2*(I·N)*N
    double dotIN = incidentDir.dot(wallNormal);
    Vec2 reflected = incidentDir - wallNormal * (2.0 * dotIN);
    return std::atan2(reflected.y, reflected.x);
}

double equalAPoint(Vec2 a, Vec2 b, double param, Vec2& result) {
    // Find point C on line AB extended such that |AC| = param * |AB|
    Vec2 dir = b - a;
    result = a + dir * param;
    return distance(a, result);
}

double pointPerpendLine(Vec2 a, Vec2 b, LineEquation& result,
                        Vec2& crossPoint) {
    result = lineFromTwoPoints(a, b);
    auto perpResult = perpendicularLine({0, 0}, result, crossPoint);
    return distance({0, 0}, crossPoint);
}

// ═══════════════════════════════════════════════════════════════
//  Bezier curves
// ═══════════════════════════════════════════════════════════════

static double bernstein(int i, int n, double t) {
    // Binomial coefficient approximation via pre-computed factors
    // For small n (<= 3) used in this project
    if (n == 1) {
        return (i == 0) ? (1.0 - t) : t;
    }
    if (n == 2) {
        if (i == 0) return (1.0 - t) * (1.0 - t);
        if (i == 1) return 2.0 * (1.0 - t) * t;
        return t * t;
    }
    if (n == 3) {
        if (i == 0) return (1.0 - t) * (1.0 - t) * (1.0 - t);
        if (i == 1) return 3.0 * (1.0 - t) * (1.0 - t) * t;
        if (i == 2) return 3.0 * (1.0 - t) * t * t;
        return t * t * t;
    }
    return 0.0;
}

std::vector<Vec2> bezier1(Vec2 p0, Vec2 p1, int numPoints) {
    std::vector<Vec2> result;
    result.reserve(numPoints);
    for (int i = 0; i < numPoints; ++i) {
        double t = (numPoints > 1) ? static_cast<double>(i) / (numPoints - 1) : 0.0;
        result.push_back({
            p0.x * (1.0 - t) + p1.x * t,
            p0.y * (1.0 - t) + p1.y * t
        });
    }
    return result;
}

std::vector<Vec2> bezier2(Vec2 p0, Vec2 p1, Vec2 p2, int numPoints) {
    std::vector<Vec2> result;
    result.reserve(numPoints);
    for (int i = 0; i < numPoints; ++i) {
        double t = (numPoints > 1) ? static_cast<double>(i) / (numPoints - 1) : 0.0;
        double b0 = bernstein(0, 2, t);
        double b1 = bernstein(1, 2, t);
        double b2 = bernstein(2, 2, t);
        result.push_back({
            p0.x * b0 + p1.x * b1 + p2.x * b2,
            p0.y * b0 + p1.y * b1 + p2.y * b2
        });
    }
    return result;
}

std::vector<Vec2> bezier3(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, int numPoints) {
    std::vector<Vec2> result;
    result.reserve(numPoints);
    for (int i = 0; i < numPoints; ++i) {
        double t = (numPoints > 1) ? static_cast<double>(i) / (numPoints - 1) : 0.0;
        double b0 = bernstein(0, 3, t);
        double b1 = bernstein(1, 3, t);
        double b2 = bernstein(2, 3, t);
        double b3 = bernstein(3, 3, t);
        result.push_back({
            p0.x * b0 + p1.x * b1 + p2.x * b2 + p3.x * b3,
            p0.y * b0 + p1.y * b1 + p2.y * b2 + p3.y * b3
        });
    }
    return result;
}

std::vector<Vec2> bezierN(Vec2 p0, const std::vector<Vec2>& control,
                          Vec2 pn, int numPoints) {
    int n = static_cast<int>(control.size()) + 1;  // degree
    std::vector<Vec2> result;
    result.reserve(numPoints);

    for (int i = 0; i < numPoints; ++i) {
        double t = (numPoints > 1) ? static_cast<double>(i) / (numPoints - 1) : 0.0;
        Vec2 pt = p0 * std::pow(1.0 - t, n);
        for (size_t j = 0; j < control.size(); ++j) {
            // Simplified: use de Casteljau instead of full polynomial for n > 3
            // For this project, n is typically very small
        }
        // This is a simplified placeholder — full de Casteljau would be used
        // for arbitrary-degree Bezier curves
        result.push_back(pt);
    }
    return result;
}

// ═══════════════════════════════════════════════════════════════
//  Legacy LMDIF (Fortran) — thin forwarder
// ═══════════════════════════════════════════════════════════════

int matrixInverseSVD(double a[], int m, int n,
                     double b[], double x[],
                     double aa[], double eps,
                     double u[], double v[], int ka) {
    // This is a thin wrapper around the original SVD-based matrix inversion.
    // The original Geometry.cpp implementation uses SVD decomposition (muav, ginv, gmiv).
    //
    // For the refactored code, this function is provided as a placeholder.
    // When ENABLE_LEGACY_FORTRAN is ON, the original F2C code is compiled.
    //
    // TODO: Replace with Eigen::JacobiSVD or OpenCV::SVD for cross-platform compatibility.
    return 0;
}

int lmdif(void (*fcn)(int*, int*, double*, double*, int*),
          int* m, int* n, double* x, double* fvec,
          double* ftol, double* xtol, double* gtol,
          int* maxfev, double* epsfcn, double* diag,
          int* mode, double* factor, int* nprint,
          int* info, int* nfev,
          double* fjac, int* ldfjac, int* ipvt,
          double* qtf, double* wa1, double* wa2,
          double* wa3, double* wa4) {
    // Placeholder — the original lmdif_ (Fortran-to-C) provides this.
    // When ENABLE_LEGACY_FORTRAN is ON, link against Geometry_legacy.cpp.
    *info = -1;  // signal "not implemented"
    return 0;
}

} // namespace fira::geo
