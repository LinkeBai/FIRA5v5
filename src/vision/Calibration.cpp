/// @file Calibration.cpp
/// @brief Camera calibration implementation using OpenCV.
///        Replaces the Tsai 4-step calibration in CPropBoundset.cpp.
/// @date 2026-07-06

#include "Calibration.hpp"
#include "core/Log.hpp"
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <sstream>
#include <cstdint>
#include <cstring>

namespace fira {

Calibration::Calibration() = default;

// ── Point Collection ───────────────────────────────────────────

void Calibration::addPoint(cv::Point2f imagePoint, Vec2 worldPoint) {
    imagePoints_.push_back(imagePoint);
    // World points are coplanar on the field (z = 0)
    worldPoints_.push_back(cv::Point3f(
        static_cast<float>(worldPoint.x),
        static_cast<float>(worldPoint.y), 0.0f));
}

void Calibration::clearPoints() {
    imagePoints_.clear();
    worldPoints_.clear();
    calibrated_ = false;
}

// ── Calibration ────────────────────────────────────────────────

bool Calibration::calibrate(cv::Size imageSize) {
    if (imagePoints_.size() < 4) return false;  // 单应性最少 4 点

    // ── 路径 1（首选）：平面单应矩阵 ──
    // 俯视固定相机 + 平面场地，像素↔世界就是平面到平面的射影变换。
    // 2026-07-08：这是本场景的正确模型，也是崩溃修复的关键——
    // cv::calibrateCamera 对"单视图 + 所有点共面"会退化并抛 cv::Exception，
    // 且对鱼眼镜头容易拟合出发散的畸变参数；findHomography + RANSAC 对
    // 平面点集最稳健，不建模镜头畸变但足够比赛用。
    try {
        std::vector<cv::Point2f> world2d;
        world2d.reserve(worldPoints_.size());
        for (const auto& p : worldPoints_) world2d.emplace_back(p.x, p.y);
        homography_ = cv::findHomography(imagePoints_, world2d, cv::RANSAC, 5.0);
        if (!homography_.empty()) {
            homographyMode_ = true;
            calibrated_ = true;
            // 近似内参供 toCameraParams 兼容旧接口（单应模型无严格 Tsai 参数）
            cameraMatrix_ = cv::Mat::eye(3, 3, CV_64F);
            cameraMatrix_.at<double>(0, 2) = imageSize.width  / 2.0;
            cameraMatrix_.at<double>(1, 2) = imageSize.height / 2.0;
            distCoeffs_ = cv::Mat::zeros(5, 1, CV_64F);
            rvec_.release();  // 单应模式无外参，保持为空（toCameraParams 已防空）
            tvec_.release();
            return true;
        }
    } catch (const cv::Exception&) {
        // 落入路径 2
    }

    // ── 路径 2（回退）：完整相机模型 ──
    // 仅当单应性求解失败时尝试。单视图共面配置必须带
    // CALIB_USE_INTRINSIC_GUESS，且全程 try/catch 防崩。
    try {
        cameraMatrix_ = cv::Mat::eye(3, 3, CV_64F);
        cameraMatrix_.at<double>(0, 0) = 1000.0;
        cameraMatrix_.at<double>(1, 1) = 1000.0;
        cameraMatrix_.at<double>(0, 2) = imageSize.width  / 2.0;
        cameraMatrix_.at<double>(1, 2) = imageSize.height / 2.0;
        distCoeffs_ = cv::Mat::zeros(5, 1, CV_64F);

        std::vector<std::vector<cv::Point3f>> objectPoints{worldPoints_};
        std::vector<std::vector<cv::Point2f>> imagePoints{imagePoints_};
        std::vector<cv::Mat> rvecs, tvecs;

        double rms = cv::calibrateCamera(
            objectPoints, imagePoints, imageSize,
            cameraMatrix_, distCoeffs_, rvecs, tvecs,
            cv::CALIB_USE_INTRINSIC_GUESS |
            cv::CALIB_FIX_ASPECT_RATIO |
            cv::CALIB_FIX_PRINCIPAL_POINT |
            cv::CALIB_FIX_K3 | cv::CALIB_ZERO_TANGENT_DIST);

        if (!rvecs.empty()) rvec_ = rvecs[0];
        if (!tvecs.empty()) tvec_ = tvecs[0];

        if (rms < 10.0) {
            homographyMode_ = false;
            calibrated_ = true;
            return true;
        }
    } catch (const cv::Exception&) {
    }
    calibrated_ = false;
    return false;
}

// ── Ground Map ─────────────────────────────────────────────────

cv::Mat Calibration::buildGroundMap(cv::Size imageSize,
                                     cv::Size2f fieldSize) const {
    if (!calibrated_) return cv::Mat();  // 未标定则返回空 Mat（避免 CV_Assert 抛异常崩溃）

    // ── 单应矩阵模式：整幅图像坐标批量做 perspectiveTransform ──
    if (homographyMode_) {
        cv::Mat groundMap(imageSize.height, imageSize.width, CV_32FC2);
        std::vector<cv::Point2f> pixels(imageSize.width);
        std::vector<cv::Point2f> world(imageSize.width);
        for (int y = 0; y < imageSize.height; ++y) {
            for (int x = 0; x < imageSize.width; ++x)
                pixels[x] = cv::Point2f(static_cast<float>(x), static_cast<float>(y));
            cv::perspectiveTransform(pixels, world, homography_);
            auto* row = groundMap.ptr<cv::Vec2f>(y);
            for (int x = 0; x < imageSize.width; ++x) {
                float wx = std::max(0.0f, std::min(fieldSize.width,  world[x].x));
                float wy = std::max(0.0f, std::min(fieldSize.height, world[x].y));
                row[x] = cv::Vec2f(wx, wy);
            }
        }
        return groundMap;
    }

    // ── 完整相机模型模式 ──
    // 防御：相机模型参数不全（例如只标了单应、或 yml 是旧格式缺 rvec）
    // 时直接返回空，绝不对空矩阵调 Rodrigues/inv（会抛 cv::Exception）。
    if (rvec_.empty() || tvec_.empty() || cameraMatrix_.empty() ||
        rvec_.total() < 3 || tvec_.total() < 3) {
        return cv::Mat();
    }

    // Build the undistort + rectify map
    cv::Mat newCameraMatrix = cv::getOptimalNewCameraMatrix(
        cameraMatrix_, distCoeffs_, imageSize, 1.0, imageSize);

    cv::Mat map1, map2;
    cv::initUndistortRectifyMap(
        cameraMatrix_, distCoeffs_, cv::Mat(),
        newCameraMatrix, imageSize, CV_32FC2, map1, map2);

    // Now we need to add perspective transformation:
    // Use the extrinsics (rvec, tvec) to map pixel→world on z=0 plane.
    cv::Mat rotMat;
    cv::Rodrigues(rvec_, rotMat);

    // For each pixel, compute where it maps to in world coordinates
    // using the inverse perspective projection onto the z=0 plane.
    cv::Mat groundMap(imageSize.height, imageSize.width, CV_32FC2);

    // Pre-compute inverse camera matrix
    cv::Mat invK = cameraMatrix_.inv();

    // Extract rotation matrix and translation
    cv::Mat R = rotMat;
    cv::Mat T = tvec_;

    for (int y = 0; y < imageSize.height; ++y) {
        auto* row = groundMap.ptr<cv::Vec2f>(y);
        for (int x = 0; x < imageSize.width; ++x) {
            // 1. Undistort pixel
            cv::Vec2f undistorted = map1.at<cv::Vec2f>(y, x);

            // 2. Back-project to normalized camera coords
            cv::Mat uv = (cv::Mat_<double>(3, 1)
                << undistorted[0], undistorted[1], 1.0);
            cv::Mat ray = invK * uv; // ray in camera frame

            // 3. Rotate to world frame
            cv::Mat rayW = R.t() * ray; // R^T * ray

            // 4. Intersect with z=0 plane
            // Camera center in world: C = -R^T * T
            cv::Mat C = -R.t() * T;
            double Cz = C.at<double>(2, 0);
            double rz = rayW.at<double>(2, 0);

            if (std::abs(rz) < 1e-10) {
                row[x] = cv::Vec2f(-1, -1); // invalid
            } else {
                double t = -Cz / rz;
                double wx = C.at<double>(0, 0) + t * rayW.at<double>(0, 0);
                double wy = C.at<double>(1, 0) + t * rayW.at<double>(1, 0);

                // Clamp to field
                wx = std::max(0.0, std::min(static_cast<double>(fieldSize.width), wx));
                wy = std::max(0.0, std::min(static_cast<double>(fieldSize.height), wy));

                row[x] = cv::Vec2f(static_cast<float>(wx),
                                   static_cast<float>(wy));
            }
        }
    }

    return groundMap;
}

// ── Convert to CameraParams ────────────────────────────────────

CameraParams Calibration::toCameraParams() const {
    CameraParams p;
    if (!calibrated_) return p;

    // 防御：rvec_/tvec_ 必须是 3×1，否则后续 at() 越界
    if (rvec_.rows < 3 || rvec_.cols != 1 ||
        tvec_.rows < 3 || tvec_.cols != 1) {
        // 外参无效（例如只有单应矩阵模式），只填充内参
        p.cx = cameraMatrix_.at<double>(0, 2);
        p.cy = cameraMatrix_.at<double>(1, 2);
        p.f  = cameraMatrix_.at<double>(0, 0);
        p.sx = cameraMatrix_.at<double>(0, 0) /
               cameraMatrix_.at<double>(1, 1);
        if (!distCoeffs_.empty()) p.k1 = distCoeffs_.at<double>(0, 0);
        return p;
    }

    p.cx = cameraMatrix_.at<double>(0, 2);
    p.cy = cameraMatrix_.at<double>(1, 2);
    p.f  = cameraMatrix_.at<double>(0, 0);  // fx (pixels → mm depends on sensor)
    p.sx = cameraMatrix_.at<double>(0, 0) /
           cameraMatrix_.at<double>(1, 1);  // aspect ratio
    p.k1 = distCoeffs_.at<double>(0, 0);

    // Decompose rotation vector
    cv::Mat rotMat;
    cv::Rodrigues(rvec_, rotMat);

    // Extract Euler angles (approximate)
    p.Rx = std::atan2(rotMat.at<double>(2, 1),
                      rotMat.at<double>(2, 2));
    p.Ry = std::atan2(-rotMat.at<double>(2, 0),
                      std::sqrt(sqr(rotMat.at<double>(2, 1)) +
                                sqr(rotMat.at<double>(2, 2))));
    p.Rz = std::atan2(rotMat.at<double>(1, 0),
                      rotMat.at<double>(0, 0));

    p.Tx = tvec_.at<double>(0, 0);
    p.Ty = tvec_.at<double>(1, 0);
    p.Tz = tvec_.at<double>(2, 0);

    return p;
}

// ── File I/O ───────────────────────────────────────────────────

bool Calibration::save(const std::string& filepath) const {
    if (!calibrated_) return false;

    cv::FileStorage fs(filepath, cv::FileStorage::WRITE);
    if (!fs.isOpened()) return false;

    // homographyMode 决定用哪套参数；两套都写（空 Mat 也能安全序列化）
    fs << "homography_mode" << (homographyMode_ ? 1 : 0);
    fs << "homography"    << homography_;
    fs << "camera_matrix" << cameraMatrix_;
    fs << "dist_coeffs"   << distCoeffs_;
    fs << "rvec"          << rvec_;
    fs << "tvec"          << tvec_;
    fs.release();
    return true;
}

// ── 自动标定稠密查找表 groundmap.bin ───────────────────────────
//
// 二进制格式契约（与自动标定烘焙工具逐字节一致，小端；x86 小端直读即可）：
//   偏移 0:  char[8]  magic   = "FIRAGMAP"
//   偏移 8:  uint32   version = 1
//   偏移 12: uint32   width   （必须等于 expect.width，现为 1920）
//   偏移 16: uint32   height  （必须等于 expect.height，现为 1200）
//   偏移 20: float32  数据 [height][width][2] 行主序，每像素 (worldX_cm, worldY_cm)
//   总大小 = 20 + w*h*2*4 字节（1920×1200 → 18,432,020）
//
// 语义与 buildGroundMap 产物同构：CV_32FC2，at<Vec2f>(y,x)=(worldX,worldY)。
// 世界坐标钳制由**烘焙侧**（写 bin 的工具）保证; 2026-07-21 契约修订: 钳制
// 范围从场界[0,220]×[0,180]放宽到场外 30cm 裙边——裙边内保留真实距离,
// VisionEngine 的墙外滤镜按真距裁决(场外停车/贴边活动车可分), 过滤通过后
// 由视觉层钳回场内喂策略(策略消费域不变)。加载器此处不做也不能做二次
// 校验/放开(金标保护): 数值域责任仍全在烘焙侧。存量旧表(钳到场界)兼容:
// 视觉层保留钳制签名+滞回回退路径。
cv::Mat Calibration::loadGroundMapBin(const std::string& path, cv::Size expect) {
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) {
        // 文件不存在属常态（没跑过自动标定）——不打日志，由调用方统一打点来源
        return cv::Mat();
    }

    // ── 文件头：魔数 + 版本 + 尺寸（共 20 字节）──
    char magic[8] = {};
    uint32_t version = 0, width = 0, height = 0;
    f.read(magic, sizeof(magic));
    f.read(reinterpret_cast<char*>(&version), sizeof(version));
    f.read(reinterpret_cast<char*>(&width),   sizeof(width));
    f.read(reinterpret_cast<char*>(&height),  sizeof(height));
    if (!f) {
        LOGW("VISION", "groundmap.bin 文件头截断(<20字节), 忽略: %s", path.c_str());
        return cv::Mat();
    }
    if (std::memcmp(magic, "FIRAGMAP", 8) != 0) {
        LOGW("VISION", "groundmap.bin 魔数不符(期望FIRAGMAP), 忽略: %s", path.c_str());
        return cv::Mat();
    }
    if (version != 1) {
        LOGW("VISION", "groundmap.bin 版本不支持(%u, 仅支持1), 忽略: %s",
             version, path.c_str());
        return cv::Mat();
    }
    if (static_cast<int>(width)  != expect.width ||
        static_cast<int>(height) != expect.height) {
        LOGW("VISION", "groundmap.bin 尺寸不符(%ux%u, 期望%dx%d), 忽略: %s",
             width, height, expect.width, expect.height, path.c_str());
        return cv::Mat();
    }

    // ── 数据体：float32 [h][w][2] 一次性读入（新建 Mat 必连续，可直读 data）──
    cv::Mat map(expect.height, expect.width, CV_32FC2);
    const std::streamsize bytes =
        static_cast<std::streamsize>(expect.width) * expect.height * 2 *
        static_cast<std::streamsize>(sizeof(float));
    f.read(reinterpret_cast<char*>(map.data), bytes);
    if (f.gcount() != bytes) {
        LOGW("VISION", "groundmap.bin 数据截断(读到%lld/%lld字节), 忽略: %s",
             static_cast<long long>(f.gcount()),
             static_cast<long long>(bytes), path.c_str());
        return cv::Mat();
    }
    return map;
}

bool Calibration::load(const std::string& filepath) {
    cv::FileStorage fs(filepath, cv::FileStorage::READ);
    if (!fs.isOpened()) return false;

    int hmode = 0;
    fs["homography_mode"] >> hmode;
    homographyMode_ = (hmode != 0);
    fs["homography"]    >> homography_;
    fs["camera_matrix"] >> cameraMatrix_;
    fs["dist_coeffs"]   >> distCoeffs_;
    fs["rvec"]          >> rvec_;
    fs["tvec"]          >> tvec_;
    fs.release();

    calibrated_ = homographyMode_ ? !homography_.empty() : !cameraMatrix_.empty();
    return calibrated_;
}

} // namespace fira
