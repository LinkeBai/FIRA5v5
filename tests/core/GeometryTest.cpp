/// @file GeometryTest.cpp
/// @brief Unit tests for geometry functions.

#include <catch2/catch_all.hpp>
using Catch::Approx;
#include "core/Geometry.hpp"

using namespace fira;
using namespace fira::geo;

TEST_CASE("lineFromTwoPoints", "[core][geometry]") {
    SECTION("horizontal line") {
        Vec2 a(0.0, 1.0), b(5.0, 1.0);
        auto l = lineFromTwoPoints(a, b);
        // dy=0, dx=5 => a=0, b=-5, c=5*1-0*1=5 => 0*x - 5*y + 5 = 0 => y=1
        REQUIRE(l.a == Approx(0.0));
        REQUIRE(l.b == Approx(-5.0));
        REQUIRE(l.c == Approx(5.0));
    }

    SECTION("vertical line") {
        Vec2 a(3.0, 0.0), b(3.0, 5.0);
        auto l = lineFromTwoPoints(a, b);
        // dy=5, dx=0 => a=5, b=0, c=3*0-3*5=-15 => 5*x + 0*y - 15 = 0 => x=3
        REQUIRE(l.a == Approx(5.0));
        REQUIRE(l.b == Approx(0.0));
        REQUIRE(l.c == Approx(-15.0));
    }
}

TEST_CASE("pointToLineDist", "[core][geometry]") {
    SECTION("point on line") {
        LineEquation l{1.0, 0.0, -3.0};  // x = 3
        REQUIRE(pointToLineDist({3.0, 5.0}, l) == Approx(0.0));
    }

    SECTION("point above line") {
        LineEquation l{1.0, 0.0, -3.0};  // x = 3
        REQUIRE(pointToLineDist({5.0, 0.0}, l) == Approx(2.0));
    }
}

TEST_CASE("lineLineIntersection", "[core][geometry]") {
    SECTION("perpendicular lines through origin") {
        // Line 1: x = 0 (vertical)
        LineEquation l1{1.0, 0.0, 0.0};
        // Line 2: y = 0 (horizontal)
        LineEquation l2{0.0, 1.0, 0.0};
        Vec2 result;
        REQUIRE(lineLineIntersection(l1, l2, result));
        REQUIRE(result.x == Approx(0.0));
        REQUIRE(result.y == Approx(0.0));
    }

    SECTION("offset lines") {
        LineEquation l1{1.0, 0.0, -5.0};  // x = 5
        LineEquation l2{0.0, 1.0, -3.0};  // y = 3
        Vec2 result;
        REQUIRE(lineLineIntersection(l1, l2, result));
        REQUIRE(result.x == Approx(5.0));
        REQUIRE(result.y == Approx(3.0));
    }

    SECTION("parallel lines") {
        LineEquation l1{1.0, 1.0, 0.0};
        LineEquation l2{1.0, 1.0, 5.0};
        Vec2 result;
        REQUIRE_FALSE(lineLineIntersection(l1, l2, result));
    }
}

TEST_CASE("segmentIntersection", "[core][geometry]") {
    SECTION("crossing segments") {
        Vec2 result;
        REQUIRE(segmentIntersection(
            {0.0, 0.0}, {2.0, 2.0},
            {0.0, 2.0}, {2.0, 0.0},
            result));
        REQUIRE(result.x == Approx(1.0));
        REQUIRE(result.y == Approx(1.0));
    }

    SECTION("non-crossing segments") {
        Vec2 result;
        REQUIRE_FALSE(segmentIntersection(
            {0.0, 0.0}, {1.0, 1.0},
            {2.0, 2.0}, {3.0, 3.0},
            result));
    }
}

TEST_CASE("lineCircleIntersection", "[core][geometry]") {
    Circle c{0.0, 0.0, 5.0};
    Vec2 pt1, pt2;

    SECTION("line through center") {
        LineEquation l{0.0, 1.0, 0.0};  // y = 0 (x-axis)
        int n = lineCircleIntersection(l, c, pt1, pt2);
        REQUIRE(n == 2);
        // Points should be at x=±5, y=0
        REQUIRE((std::abs(pt1.x - 5.0) < 1e-6 || std::abs(pt2.x - 5.0) < 1e-6));
        REQUIRE((std::abs(pt1.x + 5.0) < 1e-6 || std::abs(pt2.x + 5.0) < 1e-6));
    }

    SECTION("tangent line") {
        LineEquation l{1.0, 0.0, 5.0};  // x = -5 (vertical tangent)
        int n = lineCircleIntersection(l, c, pt1, pt2);
        REQUIRE(n == 1);
        REQUIRE(pt1.x == Approx(-5.0));
    }

    SECTION("no intersection") {
        LineEquation l{1.0, 0.0, 10.0};  // x = -10
        int n = lineCircleIntersection(l, c, pt1, pt2);
        REQUIRE(n == 0);
    }
}

TEST_CASE("isPointInPolygon", "[core][geometry]") {
    // Unit square
    std::vector<Vec2> square = {{0,0}, {10,0}, {10,10}, {0,10}};

    SECTION("point inside") {
        REQUIRE(isPointInPolygon({5, 5}, square));
    }

    SECTION("point outside") {
        REQUIRE_FALSE(isPointInPolygon({15, 5}, square));
    }

    SECTION("point on edge") {
        REQUIRE(isPointInPolygon({5, 0}, square));
    }
}

TEST_CASE("worldToRobot coordinate transform", "[core][geometry]") {
    // Robot at (10, 10) facing +Y (theta = PI/2)
    Pose2D robot{10.0, 10.0, PI / 2.0};

    SECTION("point directly ahead of robot") {
        Vec2 worldPt{10.0, 15.0};  // 5 cm ahead in world Y
        Vec2 robotPt = worldToRobot(worldPt, robot);
        // Robot theta=PI/2 (facing +Y world). In robot frame forward = +X, right = -Y
        REQUIRE(robotPt.x == Approx(5.0).margin(1e-6));
        REQUIRE(robotPt.y == Approx(0.0).margin(1e-6));
    }
}

TEST_CASE("robotToWorld coordinate transform", "[core][geometry]") {
    Pose2D robot{10.0, 10.0, PI / 2.0};

    SECTION("point ahead in robot frame") {
        Vec2 robotPt{5.0, 0.0};  // 5 cm ahead in robot frame (forward = +X)
        Vec2 worldPt = robotToWorld(robotPt, robot);
        REQUIRE(worldPt.x == Approx(10.0).margin(1e-6));
        REQUIRE(worldPt.y == Approx(15.0).margin(1e-6));
    }
}

TEST_CASE("bezier1 linear interpolation", "[core][geometry]") {
    Vec2 p0{0.0, 0.0};
    Vec2 p1{10.0, 10.0};

    SECTION("3 points") {
        auto pts = bezier1(p0, p1, 3);
        REQUIRE(pts.size() == 3);
        REQUIRE(pts[0].x == Approx(0.0));
        REQUIRE(pts[2].x == Approx(10.0));
        REQUIRE(pts[1].x == Approx(5.0));
    }
}
