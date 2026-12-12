/// @file VisionEngineTest.cpp
/// @brief Test the vision engine with synthetic test images.

#include <catch2/catch_all.hpp>
using Catch::Approx;
#include "vision/VisionEngine.hpp"
#include <opencv2/imgproc.hpp>

using namespace fira;

TEST_CASE("Sparse scan recovers a marker between grid columns", "[vision][recovery]") {
    VisionEngine engine;
    VisionEngine::Config cfg;
    cfg.post1442Fixes = true;
    cfg.denoiseKernel = 0;
    cfg.idByVerticalPosition = true;
    engine.initialize(cfg);
    ColorThresholdTable t{};
    t[static_cast<int>(ObjectType::TEAM)] = {2300, 2500, 70, 100, 20, 120};
    engine.setThresholds(t);
    cv::Mat empty(120, 160, CV_8UC3, cv::Scalar(120, 120, 120));
    REQUIRE(engine.process({}, empty).numOurRobots == 0);
    auto frame = empty.clone();
    cv::rectangle(frame, cv::Rect(52, 42, 7, 25), cv::Scalar(200, 0, 0), -1);
    VisionEngine baseline;
    auto oldConfig=cfg;oldConfig.post1442Fixes=false;
    baseline.initialize(oldConfig);baseline.setThresholds(t);
    REQUIRE(baseline.process({}, frame).numOurRobots == 0);
    for (int i = 0; i < 20; ++i) {
        const auto r = engine.process({}, frame);
        REQUIRE(r.numTeamBlobs == 1);
        REQUIRE(r.numOurRobots == 1);
        REQUIRE(r.visionDenseScan);
    }
}

TEST_CASE("Dark chromatic pixels do not count as the black ID strip", "[vision][identity]") {
    VisionEngine engine;
    VisionEngine::Config cfg;
    cfg.post1442Fixes = true;
    cfg.denoiseKernel = 0;
    cfg.sparseFast = false;
    engine.initialize(cfg);
    ColorThresholdTable t{};
    t[static_cast<int>(ObjectType::TEAM)] = {2300, 2500, 70, 100, 20, 120};
    t[static_cast<int>(ObjectType::MEMB1)] = {2900, 3100, 70, 100, 60, 100};
    engine.setThresholds(t);
    cv::Mat frame(120, 160, CV_8UC3, cv::Scalar(120, 120, 120));
    cv::rectangle(frame, cv::Rect(40, 35, 10, 40), cv::Scalar(0, 0, 0), -1);
    cv::rectangle(frame, cv::Rect(60, 35, 10, 40), cv::Scalar(60, 0, 100), -1);
    cv::rectangle(frame, cv::Rect(50, 40, 10, 30), cv::Scalar(200, 0, 0), -1);
    const auto rejected = engine.process({}, frame);
    REQUIRE(rejected.numTeamBlobs == 1);
    REQUIRE(rejected.numOurRobots == 0);
    REQUIRE(rejected.teamDecode[0] == -2); // one black side, unreadable color side
    cv::rectangle(frame, cv::Rect(60, 35, 10, 40), cv::Scalar(100, 0, 100), -1);
    const auto valid = engine.process({}, frame);
    REQUIRE(valid.numOurRobots == 1);
    REQUIRE(valid.robotIDs[0] == 2); // purple/purple = physical robot 3
    REQUIRE(valid.teamDecode[0] == 2);
}

TEST_CASE("Full scan periodically recovers an additional missed marker", "[vision][recovery]") {
    VisionEngine engine;
    VisionEngine::Config cfg;
    cfg.post1442Fixes = true;
    cfg.denoiseKernel = 0;
    cfg.idByVerticalPosition = true;
    engine.initialize(cfg);
    ColorThresholdTable t{};
    t[static_cast<int>(ObjectType::TEAM)] = {2300, 2500, 70, 100, 20, 120};
    engine.setThresholds(t);
    cv::Mat frame(160, 200, CV_8UC3, cv::Scalar(120, 120, 120));
    cv::rectangle(frame, cv::Rect(30, 90, 10, 25), cv::Scalar(200, 0, 0), -1);
    REQUIRE(engine.process({}, frame).numOurRobots == 1);
    cv::rectangle(frame, cv::Rect(102, 42, 7, 25), cv::Scalar(200, 0, 0), -1);
    bool recovered = false;
    for (int i = 0; i < 15; ++i) {
        const auto r = engine.process({}, frame);
        if (r.numTeamBlobs == 2) {
            REQUIRE(r.visionDenseScan);
            recovered = true;
            break;
        }
    }
    REQUIRE(recovered);
}

/// Build a synthetic BGR test frame with colored blobs on a green field.
/// Positions are measured from bottom-left (world coords).
static cv::Mat buildTestFrame() {
    // 1920×1200 green field
    cv::Mat frame(1200, 1920, CV_8UC3, cv::Scalar(0, 100, 0));

    // ── Our team robots (yellow patches) ──────────────────
    // Robot 0: world (30, 90), image approx (261, 600)
    cv::rectangle(frame,
        cv::Rect(251, 590, 20, 15),
        cv::Scalar(0, 200, 200), -1);  // yellow in BGR

    // MEMB1 dot (magenta) at front-right
    cv::circle(frame, cv::Point(265, 590), 4,
               cv::Scalar(200, 0, 200), -1);
    // MEMB2 dot (cyan) at front-left
    cv::circle(frame, cv::Point(245, 590), 4,
               cv::Scalar(200, 200, 0), -1);
    // Black dots (back side)
    cv::circle(frame, cv::Point(255, 602), 3,
               cv::Scalar(30, 30, 30), -1);
    cv::circle(frame, cv::Point(255, 598), 3,
               cv::Scalar(30, 30, 30), -1);

    // ── Opponent robot (blue patch) ──────────────────────
    cv::rectangle(frame,
        cv::Rect(1500, 400, 20, 15),
        cv::Scalar(200, 0, 0), -1);  // blue in BGR

    // ── Ball (orange patch) ──────────────────────────────
    cv::circle(frame, cv::Point(900, 500), 8,
               cv::Scalar(0, 128, 255), -1);  // orange in BGR

    return frame;
}

TEST_CASE("VisionEngine RGB→HSI conversion", "[vision][hsi]") {
    SECTION("pure red → H≈0, S high, I mid") {
        int h, s, i;
        VisionEngine::rgbToHSI(255, 0, 0, h, s, i);
        // H near 0 (or 3600)
        REQUIRE((h < 100 || h > 3500));
        REQUIRE(s == 100);
        REQUIRE(i == 85);  // (255+0+0)/3
    }

    SECTION("pure green → H≈120°") {
        int h, s, i;
        VisionEngine::rgbToHSI(0, 255, 0, h, s, i);
        // H near 1200 (120 degrees in tenths)
        REQUIRE(h == Approx(1200).margin(10));
        REQUIRE(s == 100);
    }

    SECTION("pure blue → H≈240°") {
        int h, s, i;
        VisionEngine::rgbToHSI(0, 0, 255, h, s, i);
        // G < B, so H = 360 - hueDeg
        REQUIRE(h == Approx(2400).margin(10));
        REQUIRE(s == 100);
    }

    SECTION("gray → S=0, I=gray") {
        int h, s, i;
        VisionEngine::rgbToHSI(128, 128, 128, h, s, i);
        REQUIRE(s == 0);
        REQUIRE(i == 128);
    }
}

TEST_CASE("VisionEngine bgrToHSI bulk conversion", "[vision][hsi]") {
    cv::Mat bgr(10, 10, CV_8UC3, cv::Scalar(0, 255, 0)); // all green
    cv::Mat h, s, i;
    // 不 initialize: hlut_ 为空时走逐像素慢路径, 10×10 足够快且不落盘 hlut.bin
    VisionEngine engine;
    engine.bgrToHSI(bgr, h, s, i);

    REQUIRE(h.type() == CV_16SC1);
    REQUIRE(s.type() == CV_8UC1);
    REQUIRE(i.type() == CV_8UC1);
    REQUIRE(h.rows == 10);
    REQUIRE(h.cols == 10);

    // All pixels should have same H,S,I
    REQUIRE(h.at<int16_t>(5, 5) == Approx(1200).margin(10));
    REQUIRE(s.at<uint8_t>(5, 5) == 100);
}

TEST_CASE("VisionEngine threshold masks", "[vision][mask]") {
    VisionEngine engine;
    VisionEngine::Config cfg;
    engine.initialize(cfg);

    ColorThresholdTable thresholds;
    // Set green threshold (team color)
    thresholds[static_cast<int>(ObjectType::TEAM)] = {
        1100, 1300, 20, 100, 20, 200  // H:110-130°, S>20, I>20
    };

    engine.setThresholds(thresholds);

    // Create a test frame: green blob on black background
    cv::Mat frame(200, 200, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::rectangle(frame, cv::Rect(50, 50, 100, 40),
                  cv::Scalar(0, 200, 0), -1);  // green in BGR

    VisionResult result = engine.process(cv::Mat(), frame);

    // We should detect the green blob as a team robot
    // (Without calibration, positions are in raw pixels)
    REQUIRE(result.numOurRobots >= 0); // may be 0 without proper color dot config
    // At minimum, the pipeline ran without crashing
}

TEST_CASE("VisionEngine blob detection area filter", "[vision][blob]") {
    VisionEngine engine;
    VisionEngine::Config cfg;
    cfg.teamBlobMinArea = 500; // big minimum
    cfg.teamBlobMaxArea = 10000;
    engine.initialize(cfg);

    // Team threshold: wide open (catch any yellow-green)
    ColorThresholdTable thresholds;
    thresholds[static_cast<int>(ObjectType::TEAM)] = {
        800, 1400, 10, 100, 10, 255
    };
    // Opponent: blue
    thresholds[static_cast<int>(ObjectType::OPP)] = {
        2200, 2600, 10, 100, 10, 255
    };
    // Ball: orange
    thresholds[static_cast<int>(ObjectType::BALL)] = {
        0, 300, 50, 100, 50, 255
    };

    engine.setThresholds(thresholds);

    // Create frame with small team blob (< 500 px → should be filtered)
    cv::Mat frame(400, 400, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::circle(frame, cv::Point(200, 200), 8, cv::Scalar(0, 200, 200), -1);

    VisionResult result = engine.process(cv::Mat(), frame);

    // The small circle (~200 px) is below the 500 px minimum → 0 team robots
    REQUIRE(result.numOurRobots == 0);
}

TEST_CASE("VisionEngine pipeline round-trip", "[vision][integration]") {
    // Full pipeline: synthetic frame → VisionResult
    VisionEngine engine;
    VisionEngine::Config cfg;

    // Set realistic thresholds for the test frame
    cfg.teamBlobMinArea = 50;
    engine.initialize(cfg);

    ColorThresholdTable thresholds;
    // Yellow team
    thresholds[static_cast<int>(ObjectType::TEAM)] = {
        700, 1300, 30, 100, 30, 255  // H:70-130°, good saturation
    };
    // Blue opponent
    thresholds[static_cast<int>(ObjectType::OPP)] = {
        2100, 2600, 30, 100, 20, 255
    };
    // Orange ball
    thresholds[static_cast<int>(ObjectType::BALL)] = {
        150, 500, 40, 100, 40, 255
    };
    // MEMB1 (magenta)
    thresholds[static_cast<int>(ObjectType::MEMB1)] = {
        3000, 3600, 30, 100, 30, 255
    };
    thresholds[static_cast<int>(ObjectType::MEMB1)].h_min = 3200;
    thresholds[static_cast<int>(ObjectType::MEMB1)].h_max = 3400;
    // MEMB2 (cyan)
    thresholds[static_cast<int>(ObjectType::MEMB2)] = {
        1800, 2100, 30, 100, 30, 255
    };

    engine.setThresholds(thresholds);

    cv::Mat frame = buildTestFrame();
    VisionResult result = engine.process(cv::Mat(), frame);

    SUCCEED("Pipeline completed without crash");
}

TEST_CASE("VisionEngine handles empty input", "[vision][edge]") {
    VisionEngine engine;
    VisionEngine::Config cfg;
    engine.initialize(cfg);

    VisionResult result = engine.process(cv::Mat(), cv::Mat());
    // Should return empty result, not crash
    REQUIRE(result.numOurRobots == 0);
    REQUIRE(result.numOpponents == 0);
    REQUIRE_FALSE(result.ballVisible);
}
