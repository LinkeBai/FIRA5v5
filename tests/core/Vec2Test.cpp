/// @file Vec2Test.cpp
/// @brief Unit tests for core Vec2 type.

#include <catch2/catch_all.hpp>
#include "core/Types.hpp"

using Catch::Approx;

using namespace fira;

TEST_CASE("Vec2 construction and access", "[core][vec2]") {
    SECTION("default constructor") {
        Vec2 v;
        REQUIRE(v.x == 0.0);
        REQUIRE(v.y == 0.0);
    }

    SECTION("parameterized constructor") {
        Vec2 v(3.0, 4.0);
        REQUIRE(v.x == 3.0);
        REQUIRE(v.y == 4.0);
    }
}

TEST_CASE("Vec2 arithmetic", "[core][vec2]") {
    Vec2 a(1.0, 2.0);
    Vec2 b(3.0, 4.0);

    SECTION("addition") {
        Vec2 c = a + b;
        REQUIRE(c.x == 4.0);
        REQUIRE(c.y == 6.0);
    }

    SECTION("subtraction") {
        Vec2 c = a - b;
        REQUIRE(c.x == -2.0);
        REQUIRE(c.y == -2.0);
    }

    SECTION("scalar multiplication") {
        Vec2 c = a * 3.0;
        REQUIRE(c.x == 3.0);
        REQUIRE(c.y == 6.0);
    }

    SECTION("scalar division") {
        Vec2 c = b / 2.0;
        REQUIRE(c.x == 1.5);
        REQUIRE(c.y == 2.0);
    }
}

TEST_CASE("Vec2 geometric operations", "[core][vec2]") {
    SECTION("length of (3,4) = 5") {
        Vec2 v(3.0, 4.0);
        REQUIRE(v.length() == Approx(5.0));
    }

    SECTION("length of zero vector") {
        Vec2 v;
        REQUIRE(v.length() == 0.0);
    }

    SECTION("length squared") {
        Vec2 v(3.0, 4.0);
        REQUIRE(v.lengthSq() == 25.0);
    }

    SECTION("dot product") {
        Vec2 a(1.0, 0.0);
        Vec2 b(0.0, 1.0);
        REQUIRE(a.dot(b) == 0.0);
        REQUIRE(a.dot(a) == 1.0);
    }

    SECTION("cross product") {
        Vec2 a(1.0, 0.0);
        Vec2 b(0.0, 1.0);
        REQUIRE(a.cross(b) == Approx(1.0));
    }

    SECTION("distance") {
        Vec2 a(0.0, 0.0);
        Vec2 b(3.0, 4.0);
        REQUIRE(a.distTo(b) == Approx(5.0));
    }

    SECTION("normalize") {
        Vec2 v(3.0, 4.0);
        Vec2 n = v.normalized();
        REQUIRE(n.length() == Approx(1.0));
        REQUIRE(n.x == Approx(0.6));
        REQUIRE(n.y == Approx(0.8));
    }

    SECTION("normalize zero vector") {
        Vec2 v(0.0, 0.0);
        Vec2 n = v.normalized();
        REQUIRE(n.x == 0.0);
        REQUIRE(n.y == 0.0);
    }
}

TEST_CASE("Angle normalization", "[core][angles]") {
    SECTION("normalizeAngle2PI") {
        REQUIRE(normalizeAngle2PI(0.0) == Approx(0.0));
        REQUIRE(normalizeAngle2PI(2.0 * PI) == Approx(0.0));
        REQUIRE(normalizeAngle2PI(-PI) == Approx(PI));
        REQUIRE(normalizeAngle2PI(4.0 * PI) == Approx(0.0));
    }

    SECTION("normalizeAnglePI") {
        REQUIRE(normalizeAnglePI(0.0) == Approx(0.0));
        REQUIRE(normalizeAnglePI(3.0 * PI / 2.0) == Approx(-PI / 2.0));
        REQUIRE(normalizeAnglePI(-3.0 * PI / 2.0) == Approx(PI / 2.0));
    }
}

TEST_CASE("ColorThreshold matching", "[core][color]") {
    ColorThreshold thresh;
    thresh.h_min = 100;
    thresh.h_max = 500;
    thresh.s_min = 20;
    thresh.s_max = 80;
    thresh.i_min = 50;
    thresh.i_max = 200;

    SECTION("within range") {
        REQUIRE(thresh.matches(300, 50, 128));
    }

    SECTION("H out of range") {
        REQUIRE_FALSE(thresh.matches(50, 50, 128));
    }

    SECTION("S out of range") {
        REQUIRE_FALSE(thresh.matches(300, 10, 128));
    }

    SECTION("I out of range") {
        REQUIRE_FALSE(thresh.matches(300, 50, 10));
    }
}

TEST_CASE("ColorThreshold H wrap-around", "[core][color]") {
    // H range crossing 0/360 boundary
    ColorThreshold thresh;
    thresh.h_min = 3500;  // 350 degrees
    thresh.h_max = 200;   // 20 degrees
    thresh.s_min = 0;
    thresh.s_max = 100;
    thresh.i_min = 0;
    thresh.i_max = 255;

    SECTION("in wrap-around range (high)") {
        REQUIRE(thresh.matches(3550, 50, 128));
    }

    SECTION("in wrap-around range (low)") {
        REQUIRE(thresh.matches(100, 50, 128));
    }

    SECTION("out of wrap-around range") {
        REQUIRE_FALSE(thresh.matches(2000, 50, 128));
    }
}
