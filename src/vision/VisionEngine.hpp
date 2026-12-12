#pragma once
/// @file VisionEngine.hpp
/// @brief OpenCV-based vision pipeline for FIRA 5v5 robot soccer.
/// @date 2026-07-06
///
/// Replaces the original MFC vision code:
///   - IdentifyAll()        → process()
///   - FindPixel()          → pixelMatches()
///   - SearchTeam()         → detectTeamBlobs()   (region growing → cv::findContours)
///   - SeachOppAndBall()    → detectSimpleBlobs() (centroid from moments)
///   - IdentiRobo()         → identifyRobots()
///   - FindBlackID/FindRobotID → readRobotID()
///   - RobotInforFilter()   → associateWithHistory() (nearest-neighbor)
///   - BallPosFilter()      → guessBallFromRobots()
///
/// Color space: HSI (not HSV) — preserves backwards compatibility with
/// existing threshold tables. H: 0-3600 (tenths of degrees),
/// S: 0-100, I: 0-255.

#include "core/Types.hpp"
#include "vision/OppTracker.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/geometry/2d.hpp>   // OpenCV 5.0: moments, fitEllipse moved here
#include <opencv2/video/tracking.hpp>

#include <array>
#include <deque>
#include <optional>

namespace fira {

// ── Per-blob detection info (internal) ─────────────────────────

/// Raw detection before identification.
struct BlobInfo {
    Vec2   centroidPixel;     // centroid in image coords
    double orientation;       // principal axis angle (rad) — for team only
    double area;              // pixel count
    cv::Rect bbox;            // bounding box in image
    cv::Point2f corners[4];   // reference corners (for team ID reading)

    // For team robots: 4 reference points for black-dot / color-dot reading
    std::array<cv::Point2i, 4> refPoints;
    double patchLength = 20.0; // m_Length equivalent
};

// ── Vision Engine ──────────────────────────────────────────────

class VisionEngine {
public:
    /// Configuration
    struct Config {
        /// 色块面积过滤(像素)。与陈旭东原版 Globe.h 一致（同为 1920×1200）：
        /// TEAMSIZE 100~700、OPPSIZE 35~700、BALLSIZE 40~600。队标块本就是
        /// 小色标(bbox 3~45 像素)，放太宽会把场地/大片杂色误当队标块。
        // 检测用降噪核(中值滤波,奇数)。高增益噪点下稳住掩码/色点读取(治1/3闪)。
        // 0或1=关闭; 3=轻度(默认,起点温和,几乎不糊色点); 5=较强(色点小,别超5)。
        // 只作用于【检测】图,不影响画面显示。噪点根治仍靠对焦+曝光增益配平+加灯。
        int denoiseKernel = 3;
        // 暗角带阈值放宽系数(2026-07-28 边角丢车): 暗角带内强度下限×此值(H/S不动)。
        // 1.0=关闭。默认0.7≈容忍角落亮度掉30%。vision_tune.ini: edgeRelax。
        double edgeRelax = 0.7;
        // 稀疏种子快路径(2026-07-27, 移植陈旭东原版 IdentifyAll 架构): 10px跳格采种子
        // (2.3万判定/帧, 非160万)+命中泛洪填充, 视觉~13ms→~4ms。找到的队标块数少于
        // 上帧识别数时当帧自动回落密集路径(掩码+形态学+CCL, 治碎裂/粘连)。true=开。
        bool sparseFast = true;
        bool post1442Fixes = false; // Plug-in recovery and strict black-strip fixes.
        // 高目标视差修正(2026-07-21 真机实锤: 相机看到的是 7.5cm 车顶, 越靠画面
        // 边缘越被推离像主点——我方半场读数系统性偏小 → 后卫线物理前提/边缘车
        // 被钳制场外)。>0=启用, 值=相机镜头离地高度 cm(parallax.ini 配置);
        // 修正: 真位置 = 天底点 + (读数-天底点)×(H-目标高)/H。0=关闭(历史行为)。
        double parallaxCamH = 0.0;
        int teamBlobMinArea = 70;    // 偏暗的 3/5 号黄块面积小，下限放低(读号强过滤杂块)
        int teamBlobMaxArea = 1200;  // 旧版700; 实测本场地1/2号车黄块面积717~719被卡线上
                                     // →"老是丢信号"。放宽到1200(单块最大~720+光照余量),
                                     // 两车贴合的合并块(≈2×540+桥)仍基本被挡。[偏离旧版:调参]
        // 2026-07-14 现场修: 对手主色块与我方队标块同尺寸(本场地实测 717~719px),
        // 旧上限 700 把真对手整块滤掉 → "蓝车一直识别不出来"。对齐 TEAM 的实测调参。
        int oppBlobMinArea  = 35;
        int oppBlobMaxArea  = 1200;   // 旧 700(老相机分辨率的值)
        int ballBlobMinArea = 40;
        int ballBlobMaxArea = 600;

        /// Grid scan step (original GRIDSIZE)
        int gridStep = 10;

        /// 车号识别方式：false=用色标点解码(readRobotID，已按陈旭东原版修正，
        /// 读每辆车真实车号，车乱跑也不串号；需要每辆车顶贴好 MEM 色标——用户已贴)；
        /// true=按场地垂直位置从下到上临时编号(1-5)，仅用于没贴色标时的静态验证。
        bool idByVerticalPosition = false;

        /// Distance gate for nearest-neighbor association (world cm)
        double associationGate = 30.0;

        /// Calibration: camera params
        CameraParams camParams;

        /// Pixel→world lookup table (WIDTH × HEIGHT).
        /// groundMap.at<cv::Vec2f>(y, x) = (worldX, worldY) in cm.
        cv::Mat groundMap;

        /// Bayer→BGR 转换码（cv::COLOR_Bayer*2BGR）。仅内部 demosaic() 兜底路径
        /// 使用；主路径由 MainWindow 用相机检测格式预转好。默认 BayerBG2BGR
        /// （本机大恒相机实测为 BGGR 排列）。
        int bayerPattern = cv::COLOR_BayerBG2BGR;
    };

    VisionEngine();
    ~VisionEngine();

    /// Initialize with configuration.
    void initialize(const Config& cfg);

    /// Process a raw Bayer image and return structured vision result.
    /// @param rawBayer  Raw Bayer-format image from the camera (1920×1200 × 8-bit).
    ///                  Can be cv::Mat (CV_8UC1) containing raw Bayer data.
    /// @param rgbFrame  Pre-converted RGB frame (if already demosaicked).
    ///                  If non-empty, Bayer conversion is skipped.
    /// @return Structured detection result.
    VisionResult process(const cv::Mat& rawBayer,
                         const cv::Mat& rgbFrame = cv::Mat());

    /// Set color thresholds for all 8 object types.
    void setThresholds(const ColorThresholdTable& thresholds);

    /// Get current thresholds.
    const ColorThresholdTable& thresholds() const { return thresholds_; }

    /// Get current config (for post-calibration groundMap injection).
    const Config& config() const { return cfg_; }

    /// Compute the RGB→Hue LUT (256×256×256 → int, H in tenths of degrees).
    /// Call once at startup. Returns a 64MB 3D array.
    /// Kept for compatibility with original HLUT system.
    static void buildHLUT(int*** hlut);

    /// Compute HSI for a single RGB pixel.
    /// h: 0-3600 (tenths of degrees), s: 0-100, i: 0-255
    static void rgbToHSI(uint8_t r, uint8_t g, uint8_t b,
                         int& h, int& s, int& i);

    /// Convert entire BGR image to HSI channels.
    /// h: CV_16SC1 (0-3600), s: CV_8UC1 (0-100), i: CV_8UC1 (0-255)
    /// Uses precomputed HLUT for H (O(1) lookup) — ~20-50× faster.
    /// roi 非空时只转换该区域(全尺寸输出, 区域外未初始化——仅配合同 roi 的
    /// buildMasks 使用); 空= 整帧(兼容旧调用)。
    void bgrToHSI(const cv::Mat& bgr,
                  cv::Mat& h, cv::Mat& s, cv::Mat& i,
                  const cv::Rect& roi = cv::Rect());

    /// 比赛静默模式: 关掉逐帧 vision_diag/大日志 DEBUG 落盘(无缓冲 I/O 是
    /// 热循环大户, 2026-07-24 环时实测视觉33ms含日志开销)。事件级日志不受影响。
    static void setQuietMode(bool quiet);

    /// 自动回正(2026-07-24): 相机被碰后在线求解位姿偏移 T(当前像素=T·标定像素),
    /// 世界坐标查表自动折回——比赛中无需清场重标。
    void setAlignSignature(const std::vector<cv::Point2f>& pts);  // 标定像素系签名点
    /// 尝试回正: 1=修正已更新/确认中, 0=无需/证据不足, -1=偏移超包络(需人工重标)。
    /// 内含安全闸: 内点率/残差/±50px/±8°包络/连续两次一致才生效。
    int estimateAutoAlign(const cv::Mat& bgr);
    /// 当前正向修正 T(标定像素→当前像素); 返回 false=无修正(恒等)。
    bool alignForward(double M[2][3]) const;
    /// 预加载持久化修正(开机恢复用): 直接生效, 后续签名对照照常复核/重解。
    void setAlignCorrection(const double M[2][3], double dx, double dy, double deg);
    /// 诊断量: 修正参数(全分辨率px/度)。
    void alignParams(double& dx, double& dy, double& deg) const {
        dx = alignDx_; dy = alignDy_; deg = alignDeg_;
    }

private:
    // ── Pipeline stages ──────────────────────────────────────

    /// Stage 1: Convert Bayer→BGR if needed.
    cv::Mat demosaic(const cv::Mat& rawBayer);

    /// Stage 2: Build binary masks per object type from HSI thresholds.
    /// roi 非空时逐像素判定只跑该区域(掩码全尺寸, 区域外置零)。
    void buildMasks(const cv::Mat& bgr,
                    std::array<cv::Mat, kNumObjectTypes>& masks,
                    const cv::Rect& roi = cv::Rect());

    /// Stage 3: Detect team robot blobs (with orientation).
    void detectTeamBlobs(const cv::Mat& teamMask,
                         std::vector<BlobInfo>& blobs);

    /// Stage 4: Detect opponent/ball blobs (centroid only).
    void detectSimpleBlobs(const cv::Mat& mask,
                           int minArea, int maxArea,
                           int maxWidth,
                           std::vector<BlobInfo>& blobs);

    /// Stage 5: Identify which robot is which (color dot reading).
    void identifyRobots(const cv::Mat& bgr,
                        const std::array<cv::Mat, kNumObjectTypes>& masks,
                        std::vector<BlobInfo>& teamBlobs,
                        std::array<Pose2D, 5>& robots,
                        std::array<Vec2, 5>& pixels,
                        std::array<int, 5>& ids,
                        int& numFound);

    /// Stage 5b(2026-07-20): 对手编号+朝向解码——对手标签与我方同编码方式且车号
    /// 色点同色系, 直接复用 readRobotID 链。仅供画面叠加/录制(策略不消费)。
    void identifyOpponents(const cv::Mat& bgr,
                           const std::array<cv::Mat, kNumObjectTypes>& masks,
                           std::vector<BlobInfo>& oppBlobs,
                           std::array<Pose2D, 5>& oppWorld,
                           std::array<Vec2, 5>& oppPixels,
                           std::array<int, 5>& oppIds,
                           int& numFound);

    // 对手身份确认记忆(2026-07-20 用户洞察: '真车一定解得出号, 从不解号的蓝块
    // 不是车')。解号成功即在该位置留印记(跟随车刷新, 3s过期); 原始对手检出须
    // 落在某印记附近(≤18cm)才采纳——门口固定蓝物(形状酷似标签, 场界/形状判据
    // 均失效)由此出局。保险: 整场零解号(编码不同的陌生队)时本过滤自动失效,
    // 退回场界+形状判据, 不误伤未知对手。
    struct OppConfirm { Vec2 w; long frame; };
    std::vector<OppConfirm> oppConfirms_;
    long oppFrameCounter_ = 0;
    // 对手解码降频缓存(2026-07-21 真机实锤: 对手五车上场后解码链把视觉从
    // 33ms 顶到 49-58ms, 全场掉帧车顿挫)。解码每 3 帧跑一次, 其余帧用缓存
    // ——印记 75 帧过期、拖尾印记间距 ≤24cm 且确认半径 18cm 全覆盖, 语义无损。
    std::array<Pose2D, 5> oppIdentCacheW_{};
    std::array<Vec2, 5>   oppIdentCacheP_{};
    std::array<int, 5>    oppIdentCacheId_{};
    int oppIdentCacheN_ = 0;
    Vec2 nadir_{110.0, 90.0};            ///< 相机天底点世界坐标(视差修正基准)
    cv::Rect procRoi_{};                 ///< 处理ROI(initialize从groundmap场界+边距自算; 空=整帧)
    // ── 自动回正状态 ──
    bool   alignValid_ = false;          ///< 修正生效中
    double alignFwd_[2][3] = {{1,0,0},{0,1,0}};   ///< T: 标定像素→当前像素
    double alignInv_[2][3] = {{1,0,0},{0,1,0}};   ///< T⁻¹: 查表前折回标定系
    double alignDx_ = 0, alignDy_ = 0, alignDeg_ = 0;   ///< 诊断参数
    bool   alignPend_ = false;           ///< 双确认: 待复核的候选
    double pendDx_ = 0, pendDy_ = 0, pendDeg_ = 0;
    std::vector<cv::Point2f> alignSig_;  ///< 签名点(标定像素系)
    std::array<int, 5> outFieldStreak_{}; ///< 我方逐车连续钳制帧计数(场外滞回)
    // 场外被剔除车缓存(identifyRobots 填, process 拷入 result 供画面灰显)
    std::array<Pose2D, 5> exclW_{};
    std::array<Vec2, 5>   exclP_{};
    std::array<int, 5>    exclId_{};
    int exclN_ = 0;
    Vec2 pixelToWorldElevated(cv::Point2f pixel, double objH) const;

    /// Read robot ID from blob's 4 reference dots. Also outputs the resolved
    /// 0-360° heading (outHeading, radians) via the black-dot end.
    /// verbose=true 时把黑点判定/色标判定细节写入 vision_diag.log（周期性
    /// 开启，见 identifyRobots 的 diagSum），用于现场排查某号车检测不稳。
    int readRobotID(const cv::Mat& bgr,
                    const std::array<cv::Mat, kNumObjectTypes>& masks,
                    const BlobInfo& blob,
                    double& outHeading,
                    bool verbose = false);

    /// Check if a reference point has a black dot.
    bool isBlackDot(const cv::Mat& bgr,
                    const std::array<cv::Mat, kNumObjectTypes>& masks,
                    cv::Point2i pt);

    /// Stage 6: Nearest-neighbor data association.
    void associateWithHistory(const std::vector<BlobInfo>& blobs,
                              std::array<Pose2D, 5>& robots,
                              std::array<int, 5>& ids,
                              int& numFound);

    /// Stage 7: Ball occlusion recovery.
    void guessBallFromRobots(const std::array<Pose2D, 5>& ourRobots,
                             int numOur,
                             const std::array<Vec2, 5>& oppRobots,
                             int numOpp,
                             Vec2& ball, bool& visible);

    /// Stage 8: Kalman update.
    void updateKalman(const std::array<Pose2D, 5>& robots,
                      const std::array<Vec2, 5>& opponents,
                      const Vec2& ball);

    // ── Helpers ────────────────────────────────────────────────

    /// Convert image pixel to world coordinate using groundMap.
    Vec2 pixelToWorld(cv::Point2f pixel) const;

    /// Check if an HSI pixel matches a threshold.
    static bool pixelMatches(int h, int s, int i, const ColorThreshold& thresh);

    // ── State ─────────────────────────────────────────────────

    Config cfg_;
    ColorThresholdTable thresholds_;
    bool initialized_ = false;

    /// RGB→Hue 预计算查找表 (256×256×256, 平铺为一维数组).
    /// hlut_[r*65536 + g*256 + b] = H (0-3600, tenths of degrees).
    /// 原版 FIRA MFC 代码用 int*** HLUT（64MB），这里用 int16_t 省一半内存。
    /// 有此表后 bgrToHSI 中的 H 通道只需一次数组索引，不再需要 sqrt+acos。
    std::vector<int16_t> hlut_;

    /// 检测图持久缓冲(2026-07-27 提帧率): 替代每帧 bgr.clone()(7MB分配+全幅拷贝)。
    /// 只刷新 ROI+边距带, 带外像素陈旧——下游只在 ROI 内 blob 附近采样, 永不读带外。
    cv::Mat detBuf_;
    /// HSI/掩码持久缓冲(2026-07-27 提帧率): 免每帧 ~20MB 分配/清零。ROI 内逐帧全量
    /// 覆写, ROI 外自首帧清零后恒 0(从不写)。对象由启用转停用时补一次清零(防陈旧)。
    cv::Mat hsiH_, hsiS_, hsiI_;
    std::array<cv::Mat, kNumObjectTypes> maskBuf_;
    std::array<bool, kNumObjectTypes> maskWasActive_{};

    /// 稀疏快路径状态(2026-07-27): 泛洪访问戳(整幅int32, visitId_递增=O(1)复位)
    /// + 上帧识别车数(稀疏找到的队标块<此数→当帧回落密集路径)。
    cv::Rect procRoiBase_;   // 标定烘焙的原始ROI(procRoi_=每帧与帧尺寸取交, 防异常帧越界断言)
    cv::Rect procRoiExp_;   // 画框外扩48px(贴边车几何补全, 2026-07-28)
    cv::Mat  visitStamp_;
    int32_t  visitId_ = 0;
    int      lastNumOur_ = 0;
    // 车号连续性门(2026-07-28 真机实锤: 4号与门将车号点混淆互换, 单帧瞬移110cm,
    // 交叉指令把真4号当门将开回家驶入球门。任意两车都可能混, 门对全车号对称生效)
    std::array<Vec2, 5>      idLastPos_{};
    std::array<long long, 5> idLastSeen_{{-1000, -1000, -1000, -1000, -1000}};
    std::array<Vec2, 5>      idPendPos_{};
    std::array<int, 5>       idPendCnt_{};
    std::array<double, 5>    idLastTheta_{};
    std::array<double, 5>    thPendTh_{};    // 待确认新朝向(防错朝向被闩死, 2026-07-28)
    std::array<int, 5>       thPendCnt_{};
    long long                visSeq_ = 0;
    std::vector<BlobInfo> sparseOppGeom_;   // 稀疏帧的对手几何blob(供每3帧解号复用)

    /// 单像素分类(与掩码构建同一套 LUT+阈值, 稀疏路径按需调用, 语义与掩码逐位一致)
    bool pixelMatches(const cv::Vec3b& p, const ColorThreshold& t) const;
    /// 稀疏种子扫描+泛洪: 产出 TEAM/OPP/BALL 三路 blob + 为读号在 blob 邻域按需
    /// 构建 MEMB1/MEMB2 迷你掩码补丁。返回 false=本帧建议回落密集路径。
    bool detectSparse(const cv::Mat& det,
                      std::array<cv::Mat, kNumObjectTypes>& masks,
                      std::vector<BlobInfo>& teamBlobs,
                      std::vector<BlobInfo>& oppBlobs,
                      std::vector<BlobInfo>& ballBlobs);

    /// Previous frame for tracking
    std::array<Pose2D, 5> prevRobots_;
    std::array<Vec2, 5>    prevOpponents_;
    vision::OppTracker     oppTracker_;   ///< 对手无编号色块 → 稳定槽位+漏检滑行
    Vec2                   prevBall_{0, 0};
    bool                   prevBallValid_ = false;

    /// Kalman filters (one per robot + ball)
    std::array<cv::KalmanFilter, 5>  kfRobots_;
    std::array<cv::KalmanFilter, 5>  kfOpponents_;
    cv::KalmanFilter                 kfBall_;
    std::array<bool, 5>              kfRobotInit_;
    std::array<bool, 5>              kfOppInit_;
    bool                             kfBallInit_ = false;

    /// History deques for ball trajectory prediction
    std::deque<Vec2> ballHistory_;
    static constexpr size_t kBallHistorySize = 14;
};

} // namespace fira
