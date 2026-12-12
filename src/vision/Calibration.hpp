#pragma once
/// @file Calibration.hpp
/// @brief Camera calibration using OpenCV (replaces Tsai 4-step model).
/// @date 2026-07-06
///
/// Original code:  CPropBoundset — manual 16-point Tsai calibration
///                  (Rx,Ry,Rz,Tx,Ty,Tz,f,k1,cx,cy,sx).
/// This replaces it with standard OpenCV pinhole + radial distortion.
///
/// Usage:
///   1. Collect ≥16 pixel↔world point pairs via UI.
///   2. Call calibrate() → internally calls cv::calibrateCamera().
///   3. Call buildGroundMap() → cv::initUndistortRectifyMap() + perspective
///      transform to produce a pixel→world lookup table.
///   4. Pass the groundMap to VisionEngine::Config::groundMap.

#include "core/Types.hpp"
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <vector>

namespace fira {

class Calibration {
public:
    Calibration();

    /// Add a calibration point pair (image pixel ↔ world cm).
    void addPoint(cv::Point2f imagePoint, Vec2 worldPoint);

    /// Clear all calibration points.
    void clearPoints();

    /// Number of recorded points.
    size_t pointCount() const { return imagePoints_.size(); }

    /// Run OpenCV camera calibration.
    /// @param imageSize  Capture resolution (e.g., 1920×1200).
    /// @returns true on success; camera params are stored internally.
    bool calibrate(cv::Size imageSize);

    /// Build the pixel→world lookup table (groundMap).
    /// Uses the calibrated camera params to map every image pixel
    /// to its world coordinate on the field plane (z=0 in world space).
    ///
    /// @param imageSize    Capture resolution.
    /// @param fieldSize    Field dimensions in cm (e.g., 220×180).
    /// @returns CV_32FC2 Mat (imageSize.height × imageSize.width),
    ///          each element is (worldX, worldY) in cm.
    cv::Mat buildGroundMap(cv::Size imageSize,
                           cv::Size2f fieldSize = {220.0f, 180.0f}) const;

    /// Get the intrinsics matrix (3×3).
    cv::Mat cameraMatrix() const { return cameraMatrix_.clone(); }

    /// Get the distortion coefficients (k1,k2,p1,p2,k3).
    cv::Mat distCoeffs() const { return distCoeffs_.clone(); }

    /// Get the extrinsics (rotation vector + translation vector).
    cv::Mat rvec() const { return rvec_.clone(); }
    cv::Mat tvec() const { return tvec_.clone(); }

    /// Convert to our CameraParams struct (for compatibility).
    CameraParams toCameraParams() const;

    /// Save / load calibration to file.
    bool save(const std::string& filepath) const;
    bool load(const std::string& filepath);

    /// 读自动标定稠密查找表 groundmap.bin（二进制，小端，x86 直读）。
    /// 格式契约（写方/读方必须逐字节一致）：
    ///   偏移 0:  char[8]  magic   = "FIRAGMAP"
    ///   偏移 8:  uint32   version = 1
    ///   偏移 12: uint32   width   （必须等于 expect.width）
    ///   偏移 16: uint32   height  （必须等于 expect.height）
    ///   偏移 20: float32  数据 [height][width][2] 行主序，每像素 (worldX_cm, worldY_cm)
    /// 魔数/版本/尺寸任何不符或文件截断 → 返回空 Mat 并 LOGW 原因。
    /// @returns CV_32FC2，at<Vec2f>(y,x)=(worldX,worldY)cm —— 与 buildGroundMap
    ///          产物完全同构，可直接注入 VisionEngine::Config::groundMap。
    static cv::Mat loadGroundMapBin(const std::string& path, cv::Size expect);

private:
    std::vector<cv::Point2f> imagePoints_;
    std::vector<cv::Point3f> worldPoints_;  // z=0 (coplanar on field)

    // Calibration results
    cv::Mat cameraMatrix_;   // 3×3 intrinsics
    cv::Mat distCoeffs_;     // distortion coefficients
    cv::Mat rvec_;           // rotation vector
    cv::Mat tvec_;           // translation vector

    // Fallback: homography（单应矩阵）mode — 平面标定点集远稳健于 calibrateCamera
    bool homographyMode_ = false;
    cv::Mat homography_;     // 3×3 单应矩阵 (pixel → world)

    bool calibrated_ = false;
};

} // namespace fira
