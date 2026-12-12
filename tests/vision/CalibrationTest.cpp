/// @file CalibrationTest.cpp
/// @brief Regression tests for Calibration::loadGroundMapBin (FIRAGMAP v1 契约).

#include <catch2/catch_all.hpp>
using Catch::Approx;
#include "vision/Calibration.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using namespace fira;

// 契约测试用微型尺寸 —— loadGroundMapBin 的 expect 是参数, 无须 1920×1200 全量。
static constexpr int kW = 4;
static constexpr int kH = 3;

/// RAII 临时 bin 文件: 构造时按给定头/数据写盘, 析构时删除。
/// 仓库首个文件型单测, 惯例: 一律走 std::filesystem::temp_directory_path。
struct TempBin {
    std::string path;
    explicit TempBin(const std::string& name) {
        path = (std::filesystem::temp_directory_path() / name).string();
    }
    ~TempBin() { std::remove(path.c_str()); }

    void write(const char* magic, uint32_t version, uint32_t w, uint32_t h,
               const std::vector<float>& data) const {
        std::ofstream f(path, std::ios::binary | std::ios::trunc);
        f.write(magic, 8);
        f.write(reinterpret_cast<const char*>(&version), 4);
        f.write(reinterpret_cast<const char*>(&w), 4);
        f.write(reinterpret_cast<const char*>(&h), 4);
        f.write(reinterpret_cast<const char*>(data.data()),
                static_cast<std::streamsize>(data.size() * sizeof(float)));
    }

    void writeRaw(const std::vector<char>& bytes) const {
        std::ofstream f(path, std::ios::binary | std::ios::trunc);
        f.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    }
};

/// 行主序合成数据: 像素 (x,y) → (worldX, worldY) = (10x+y, 100y+x),
/// 每个像素值唯一, 能捕获行/列/通道任何一种错位。
static std::vector<float> patternData(int w = kW, int h = kH) {
    std::vector<float> d;
    d.reserve(static_cast<size_t>(w) * h * 2);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            d.push_back(10.0f * x + y);
            d.push_back(100.0f * y + x);
        }
    return d;
}

TEST_CASE("loadGroundMapBin round-trips a valid file", "[vision][calib]") {
    TempBin bin("fira_calibtest_ok.bin");
    bin.write("FIRAGMAP", 1, kW, kH, patternData());

    cv::Mat m = Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH));
    REQUIRE_FALSE(m.empty());
    REQUIRE(m.type() == CV_32FC2);
    REQUIRE(m.cols == kW);
    REQUIRE(m.rows == kH);
    for (int y = 0; y < kH; ++y)
        for (int x = 0; x < kW; ++x) {
            const cv::Vec2f v = m.at<cv::Vec2f>(y, x);
            REQUIRE(v[0] == Approx(10.0f * x + y));
            REQUIRE(v[1] == Approx(100.0f * y + x));
        }
}

TEST_CASE("loadGroundMapBin rejects malformed files", "[vision][calib]") {
    SECTION("missing file returns empty without crashing") {
        cv::Mat m = Calibration::loadGroundMapBin(
            (std::filesystem::temp_directory_path() / "fira_calibtest_missing.bin").string(),
            cv::Size(kW, kH));
        REQUIRE(m.empty());
    }
    SECTION("bad magic") {
        TempBin bin("fira_calibtest_magic.bin");
        bin.write("FIRAGMAX", 1, kW, kH, patternData());
        REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
    }
    SECTION("unsupported version") {
        TempBin bin("fira_calibtest_ver.bin");
        for (uint32_t ver : {0u, 2u}) {
            bin.write("FIRAGMAP", ver, kW, kH, patternData());
            REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
        }
    }
    SECTION("size mismatch vs expect") {
        TempBin bin("fira_calibtest_size.bin");
        bin.write("FIRAGMAP", 1, kW + 1, kH, patternData(kW + 1, kH));
        REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
        bin.write("FIRAGMAP", 1, kW, kH - 1, patternData(kW, kH - 1));
        REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
    }
    SECTION("truncated header") {
        TempBin bin("fira_calibtest_hdr.bin");
        bin.writeRaw(std::vector<char>{'F', 'I', 'R', 'A', 'G', 'M', 'A', 'P', 1, 0});
        REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
    }
    SECTION("empty file") {
        TempBin bin("fira_calibtest_empty.bin");
        bin.writeRaw({});
        REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
    }
    SECTION("truncated payload") {
        TempBin bin("fira_calibtest_trunc.bin");
        auto half = patternData();
        half.resize(half.size() / 2);
        bin.write("FIRAGMAP", 1, kW, kH, half);
        REQUIRE(Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH)).empty());
    }
    SECTION("trailing extra bytes are tolerated (契约固化: 只读所需字节)") {
        TempBin bin("fira_calibtest_extra.bin");
        auto d = patternData();
        d.push_back(999.0f);  // 尾部多余 4 字节
        bin.write("FIRAGMAP", 1, kW, kH, d);
        cv::Mat m = Calibration::loadGroundMapBin(bin.path, cv::Size(kW, kH));
        REQUIRE_FALSE(m.empty());
        REQUIRE(m.at<cv::Vec2f>(kH - 1, kW - 1)[1] ==
                Approx(100.0f * (kH - 1) + (kW - 1)));
    }
}
