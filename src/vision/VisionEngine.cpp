/// @file VisionEngine.cpp
/// @brief OpenCV-based vision pipeline implementation.
///        Replaces ~1500 lines of vision code in FIRADlg.cpp.
/// @date 2026-07-06

#include "VisionEngine.hpp"
#include "core/Log.hpp"
#include <opencv2/calib3d.hpp>   // estimateAffine2D(自动回正仿射精化)
#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>
#include <chrono>
#include <future>
#include <string>

namespace fira {

// ── 诊断日志：写入 vision_diag.log（与可执行文件同目录），
//     每次启动清空。Qt GUI 无控制台窗口，stderr 看不到。 ──
static FILE* diagFile = nullptr;
static std::atomic<bool> g_visionQuiet{false};   // 比赛静默(逐帧诊断I/O是热循环大户)
void VisionEngine::setQuietMode(bool quiet) { g_visionQuiet = quiet; }
static void dlog(const char* fmt, ...) {
    if (g_visionQuiet) return;                   // 静默: 连 vsnprintf 都省
    if (!diagFile) {
        diagFile = fopen("vision_diag.log", "w");
        if (diagFile) setvbuf(diagFile, nullptr, _IONBF, 0);
    }
    va_list ap;
    // 保留原 vision_diag.log 落盘（用户可能依赖）
    if (diagFile) {
        va_start(ap, fmt);
        vfprintf(diagFile, fmt, ap);
        va_end(ap);
    }
    // 额外汇入统一大日志（GUI 下也可见）
    va_start(ap, fmt);
    ::fira::Log::writev(::fira::LogLevel::DEBUG, "VISION", fmt, ap);
    va_end(ap);
}

// ── Constants (from original Globe.h) ─────────────────────────
// 2026-07-14: 6→12(边长门=×5=60px)。本场地色块边长 ~27px 已贴老门限 30px,
// 对手块稍大/稍斜就被砍——与面积门 700 一起构成"蓝车识别不出来"的双杀。
static constexpr int OPPSIZEXY_DEFAULT  = 12;
static constexpr int BALLSIZEXY_DEFAULT = 6;

// ═══════════════════════════════════════════════════════════════
//  Construction
// ═══════════════════════════════════════════════════════════════

VisionEngine::VisionEngine()  = default;
VisionEngine::~VisionEngine() = default;

void VisionEngine::initialize(const Config& cfg) {
    cfg_ = cfg;
    // 天底点=画面中心的地面世界坐标(相机近似垂直吊装), 视差修正的收缩基准
    if (!cfg_.groundMap.empty()) {
        const cv::Vec2f c = cfg_.groundMap.at<cv::Vec2f>(600, 960);
        nadir_ = { c[0], c[1] };
    }
    // 处理ROI自算(2026-07-24 提速: 环时42ms中视觉33ms, 场地只占画面约2/3)——
    // 从 groundmap 找世界坐标落在场地±5cm 的像素包围盒+32px 边距, HSI/阈值/
    // 降噪只跑这个窗。粗网格(隔4像素)扫描, 初始化一次 ~几ms。无图=整帧。
    procRoi_ = cv::Rect();
    if (!cfg_.groundMap.empty()) {
        int x0 = INT_MAX, y0 = INT_MAX, x1 = -1, y1 = -1;
        for (int y = 0; y < cfg_.groundMap.rows; y += 4)
            for (int x = 0; x < cfg_.groundMap.cols; x += 4) {
                const cv::Vec2f w = cfg_.groundMap.at<cv::Vec2f>(y, x);
                if (w[0] >= -5.0f && w[0] <= 225.0f &&
                    w[1] >= -5.0f && w[1] <= 185.0f) {
                    x0 = std::min(x0, x); y0 = std::min(y0, y);
                    x1 = std::max(x1, x); y1 = std::max(y1, y);
                }
            }
        if (x1 > x0 && y1 > y0) {
            const int m = 32;
            x0 = std::max(0, x0 - m); y0 = std::max(0, y0 - m);
            x1 = std::min(cfg_.groundMap.cols - 1, x1 + m);
            y1 = std::min(cfg_.groundMap.rows - 1, y1 + m);
            procRoi_ = cv::Rect(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
            procRoiBase_ = procRoi_;
            dlog("处理ROI: (%d,%d) %dx%d (整帧%dx%d, 省%.0f%%像素)\n",
                 procRoi_.x, procRoi_.y, procRoi_.width, procRoi_.height,
                 cfg_.groundMap.cols, cfg_.groundMap.rows,
                 100.0 * (1.0 - double(procRoi_.area()) /
                          (double(cfg_.groundMap.cols) * cfg_.groundMap.rows)));
        }
    }
    prevBallValid_ = false;
    kfBallInit_  = false;
    for (int i = 0; i < 5; ++i) {
        kfRobotInit_[i] = false;
        kfOppInit_[i]   = false;
    }
    ballHistory_.clear();

    // ── 构建/加载 RGB→Hue 查找表 ──
    // 256³ = 16.7M 次 acos+sqrt，Debug 下需要 3-8 秒。
    // 首次计算后存为 hlut.bin（~32MB），后续启动秒加载。
    hlut_.resize(256 * 256 * 256);
    const char* kLutFile = "hlut.bin";
    FILE* f = fopen(kLutFile, "rb");
    if (f) {
        size_t n = fread(hlut_.data(), sizeof(int16_t), hlut_.size(), f);
        fclose(f);
        if (n == hlut_.size()) goto done;  // 文件完整有效
    }

    // 文件不存在或损坏 — 第一次启动，计算并保存
    for (int r = 0; r < 256; ++r)
        for (int g = 0; g < 256; ++g)
            for (int b = 0; b < 256; ++b) {
                int h, s, i;
                rgbToHSI(static_cast<uint8_t>(r),
                         static_cast<uint8_t>(g),
                         static_cast<uint8_t>(b), h, s, i);
                hlut_[static_cast<size_t>(r) * 65536 +
                      static_cast<size_t>(g) * 256 + b] = static_cast<int16_t>(h);
            }

    f = fopen(kLutFile, "wb");
    if (f) {
        fwrite(hlut_.data(), sizeof(int16_t), hlut_.size(), f);
        fclose(f);
    }

done:
    initialized_ = true;
}

void VisionEngine::setThresholds(const ColorThresholdTable& t) {
    thresholds_ = t;
}

// ═══════════════════════════════════════════════════════════════
//  RGB → HSI (classic IHS transform — Smith 1978)
// ═══════════════════════════════════════════════════════════════

void VisionEngine::rgbToHSI(uint8_t r, uint8_t g, uint8_t b,
                             int& h, int& s, int& i) {
    i = (static_cast<int>(r) + g + b) / 3;

    int minVal = std::min({r, g, b});
    int sum = r + g + b;
    if (sum == 0) { s = 0; h = 0; return; }

    s = static_cast<int>(100.0 * (1.0 - 3.0 * minVal / static_cast<double>(sum)));

    if (r == g && g == b) { h = 0; return; }

    double num = 0.5 * ((r - g) + (r - b));
    double den = std::sqrt(static_cast<double>(
        sqr(r - g) + (r - b) * (g - b)));
    if (den < 1e-10) { h = 0; return; }

    double theta = std::acos(num / den);
    double hueDeg = theta * 180.0 / PI;

    h = (g >= b)
        ? static_cast<int>(hueDeg * 10.0)
        : static_cast<int>((360.0 - hueDeg) * 10.0);
}

void VisionEngine::bgrToHSI(const cv::Mat& bgr,
                             cv::Mat& h, cv::Mat& s, cv::Mat& i,
                             const cv::Rect& roi) {
    // 软检查：避免 CV_Assert 抛出未处理的 cv::Exception 导致程序崩溃
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        h = cv::Mat(); s = cv::Mat(); i = cv::Mat();
        return;
    }
    int rows = bgr.rows, cols = bgr.cols;
    h.create(rows, cols, CV_16SC1);
    s.create(rows, cols, CV_8UC1);
    i.create(rows, cols, CV_8UC1);
    // ROI限定(2026-07-24 提速): 只转换场地窗, 区域外输出未初始化——调用方
    // (同 roi 的 buildMasks)绝不读取区域外。空 roi = 整帧, 老调用逐位兼容。
    const int rBeg = roi.area() > 0 ? roi.y : 0;
    const int rEnd = roi.area() > 0 ? roi.y + roi.height : rows;
    const int cBeg = roi.area() > 0 ? roi.x : 0;
    const int cEnd = roi.area() > 0 ? roi.x + roi.width : cols;

    // H 从 HLUT 查表（O(1) 数组索引），S 和 I 用廉价整数运算。
    // 相比原 rgbToHSI 逐像素 sqrt+acos，约快 20-50 倍。
    // 用裸指针访问 LUT——Debug 构建下 vector::operator[] 带边界检查，
    // 在 230 万像素的热循环里代价可观。
    const bool useLut = !hlut_.empty();
    const int16_t* lut = useLut ? hlut_.data() : nullptr;
    // 行并行(2026-07-17 科目0实锤: 视觉50-79ms独吞80%环时→10fps)。各行读写
    // 完全独立, 输出与串行逐位相同; OpenCV线程池按核数分摊。
    cv::parallel_for_(cv::Range(rBeg, rEnd), [&](const cv::Range& r0) {
    for (int y = r0.start; y < r0.end; ++y) {
        const cv::Vec3b* row = bgr.ptr<cv::Vec3b>(y);
        int16_t*  hRow = h.ptr<int16_t>(y);
        uint8_t*  sRow = s.ptr<uint8_t>(y);
        uint8_t*  iRow = i.ptr<uint8_t>(y);
        for (int x = cBeg; x < cEnd; ++x) {
            uint8_t r = row[x][2], g = row[x][1], b = row[x][0];
            if (useLut) {
                int sum = static_cast<int>(r) + g + b;
                iRow[x] = static_cast<uint8_t>(sum / 3);
                if (sum == 0) { hRow[x] = 0; sRow[x] = 0; continue; }
                int minVal = std::min({r, g, b});
                sRow[x] = static_cast<uint8_t>(100 - (300 * minVal / sum));
                hRow[x] = lut[static_cast<size_t>(r) * 65536 +
                              static_cast<size_t>(g) * 256 + b];
            } else {
                int hv, sv, iv;
                rgbToHSI(r, g, b, hv, sv, iv);
                hRow[x] = static_cast<int16_t>(hv);
                sRow[x] = static_cast<uint8_t>(sv);
                iRow[x] = static_cast<uint8_t>(iv);
            }
        }
    }
    });
}

void VisionEngine::buildHLUT(int*** hlut) {
    for (int r = 0; r < 256; ++r)
        for (int g = 0; g < 256; ++g)
            for (int b = 0; b < 256; ++b) {
                int h, s, i;
                rgbToHSI(static_cast<uint8_t>(r),
                         static_cast<uint8_t>(g),
                         static_cast<uint8_t>(b), h, s, i);
                hlut[r][g][b] = h;
            }
}

// ═══════════════════════════════════════════════════════════════
//  Demosaic
// ═══════════════════════════════════════════════════════════════

cv::Mat VisionEngine::demosaic(const cv::Mat& rawBayer) {
    if (rawBayer.empty()) return {};
    cv::Mat bgr;
    // 用相机检测到的 Bayer 格式（cfg_.bayerPattern，由 MainWindow 从 getInfo()
    // 注入）。0 表示未知/未设置 → 回退到 BayerBG（本机大恒实测 BGGR）。
    // 格式弄错会 R↔B 交换，表现为黄↔蓝互换。
    int code = cfg_.bayerPattern != 0 ? cfg_.bayerPattern : cv::COLOR_BayerBG2BGR;
    cv::cvtColor(rawBayer, bgr, code);
    return bgr;
}

// ═══════════════════════════════════════════════════════════════
//  Threshold check
// ═══════════════════════════════════════════════════════════════

bool VisionEngine::pixelMatches(int h, int s, int i,
                                const ColorThreshold& th) {
    return th.matches(h, s, i);
}

// ═══════════════════════════════════════════════════════════════
//  Stage 2: Build binary masks (one per object type)
// ═══════════════════════════════════════════════════════════════

void VisionEngine::buildMasks(
    const cv::Mat& bgr,
    std::array<cv::Mat, kNumObjectTypes>& masks,
    const cv::Rect& roi) {

    int rows = bgr.rows, cols = bgr.cols;
    const bool useRoi = roi.area() > 0;
    const int rBeg = useRoi ? roi.y : 0, rEnd = useRoi ? roi.y + roi.height : rows;
    const int cBeg = useRoi ? roi.x : 0, cEnd = useRoi ? roi.x + roi.width : cols;

    // 全通阈值（H 0-3600 / S 0-100 / I 0-255，即还没采色的默认状态）
    // 意味着整帧每个像素都匹配——掩码全白，检测无意义，还把后面的
    // 连通域分析拖到最坏情况。视为"该对象未启用"：输出全零掩码，
    // 不参与逐像素判断。全部未启用时连 HSI 全图转换都跳过。
    auto isMatchAll = [](const ColorThreshold& t) {
        return t.h_min <= 0 && t.h_max >= 3600 &&
               t.s_min <= 0 && t.s_max >= 100 &&
               t.i_min <= 0 && t.i_max >= 255;
    };
    int activeObj[kNumObjectTypes];
    ColorThreshold activeTh[kNumObjectTypes];
    int numActive = 0;
    for (int obj = 0; obj < kNumObjectTypes; ++obj) {
        const bool active = !isMatchAll(thresholds_[obj]);
        const bool sizeOk = masks[obj].rows == rows && masks[obj].cols == cols &&
                            masks[obj].type() == CV_8UC1;
        if (active) {
            if (useRoi) {
                // ROI模式(2026-07-27 持久缓冲): 区域外永不覆写→首帧/变尺寸整幅清零一次,
                // 之后复用(ROI内逐帧全量覆写, ROI外恒0)——省每帧 ~0.3ms×N幅 memset。
                if (!sizeOk) masks[obj] = cv::Mat::zeros(rows, cols, CV_8UC1);
            } else {
                masks[obj].create(rows, cols, CV_8UC1);   // 整帧逐像素全量覆写, 免清零
            }
            activeObj[numActive] = obj;
            activeTh[numActive]  = thresholds_[obj];
            numActive++;
        } else {
            // 停用对象: 首帧/变尺寸/由启用转停用时清零一次, 其余帧免 memset
            if (!sizeOk || maskWasActive_[obj])
                masks[obj] = cv::Mat::zeros(rows, cols, CV_8UC1);
        }
        maskWasActive_[obj] = active;
    }
    if (numActive == 0) return;

    cv::Mat& h = hsiH_; cv::Mat& s = hsiS_; cv::Mat& i = hsiI_;   // 持久缓冲(create复用)
    bgrToHSI(bgr, h, s, i, roi);
    if (h.empty() || s.empty() || i.empty()) return;

    // 行并行(同 bgrToHSI): 各行读写独立, 输出与串行逐位相同
    cv::parallel_for_(cv::Range(rBeg, rEnd), [&](const cv::Range& r0) {
    for (int y = r0.start; y < r0.end; ++y) {
        const int16_t* hRow = h.ptr<int16_t>(y);
        const uint8_t* sRow = s.ptr<uint8_t>(y);
        const uint8_t* iRow = i.ptr<uint8_t>(y);
        uint8_t* mRow[kNumObjectTypes];
        for (int k = 0; k < numActive; ++k)
            mRow[k] = masks[activeObj[k]].ptr<uint8_t>(y);

        for (int x = cBeg; x < cEnd; ++x) {
            int hv = hRow[x], sv = sRow[x], iv = iRow[x];
            for (int k = 0; k < numActive; ++k) {
                mRow[k][x] = activeTh[k].matches(hv, sv, iv) ? 255 : 0;
            }
        }
    }
    });
}

// ═══════════════════════════════════════════════════════════════
//  Stage 3: Team robot blobs (with orientation)
//  Replaces: SearchTeam() — scanline flood fill
// ═══════════════════════════════════════════════════════════════

// ── 队标块几何构建(密集CCL与稀疏泛洪双路复用, 2026-07-27 抽出) ──
// pts(同一坐标系) → 正常→1块 / 粘连双车→劈半2块 / 其余拒绝。几何(minAreaRect/
// 长短轴/四识别点)与历史 buildBlob 逐字一致 → 两路识别行为一致。
static void classifyBuildTeamBlob(const std::vector<cv::Point>& pts,
                                  int minArea, int maxArea, bool diag,
                                  std::vector<BlobInfo>& blobs) {
    if (pts.size() < 5) { if (diag) dlog(" → REJECT few pts\n"); return; }
    const cv::Rect bb0 = cv::boundingRect(pts);
    const int area = static_cast<int>(pts.size());
    const int bw = bb0.width, bh = bb0.height;
    if (diag) dlog("  cand: area=%d (min=%d max=%d) bbox=%dx%d", area, minArea, maxArea, bw, bh);
    // 单车正常范围(原版 SearchTeam line 3420: bbox 宽/高 ∈ (3,45))
    bool normal = area >= minArea && area <= maxArea &&
                  bw >= 3 && bw <= 45 && bh >= 3 && bh <= 45;
    // 双车粘连候选：面积/外接框超单车上限但不超两车量级。
    bool merged = !normal && area > minArea && area <= maxArea * 5 / 2 &&
                  bw >= 3 && bw <= 90 && bh >= 3 && bh <= 90;
    if (!normal && !merged) { if (diag) dlog(" → REJECT\n"); return; }

    // 由点集构建一个 blob(质心/外接框/长短轴/四识别点)并入列。
    auto buildBlob = [&](const std::vector<cv::Point>& ps, const char* tag) {
        if (ps.size() < 5) return;
        BlobInfo blob;
        blob.area = static_cast<int>(ps.size());
        blob.bbox = cv::boundingRect(ps);
        double sx = 0, sy = 0;
        for (auto& p : ps) { sx += p.x; sy += p.y; }
        blob.centroidPixel = { sx / ps.size(), sy / ps.size() };
        cv::RotatedRect rr = cv::minAreaRect(ps);
        cv::Point2f cor[4];
        rr.points(cor);
        cv::Point2f ea = cor[1] - cor[0], eb = cor[2] - cor[1];
        double la = cv::norm(ea), lb = cv::norm(eb);
        cv::Point2f longDir, shortDir; double lng, sht;
        if (la >= lb) { longDir = ea * (1.0/std::max(la,1.0)); shortDir = eb * (1.0/std::max(lb,1.0)); lng=la; sht=lb; }
        else          { longDir = eb * (1.0/std::max(lb,1.0)); shortDir = ea * (1.0/std::max(la,1.0)); lng=lb; sht=la; }
        blob.orientation = std::atan2(longDir.y, longDir.x);
        const cv::Point2f C(static_cast<float>(blob.centroidPixel.x),
                            static_cast<float>(blob.centroidPixel.y));
        const double so = sht;
        const double lo = lng * 0.25;
        auto P = [&](double s, double l) -> cv::Point2i {
            cv::Point2f p = C + shortDir * static_cast<float>(s) + longDir * static_cast<float>(l);
            return { cvRound(p.x), cvRound(p.y) };
        };
        blob.refPoints[0] = P(-so, -lo);
        blob.refPoints[1] = P(-so, +lo);
        blob.refPoints[2] = P(+so, -lo);
        blob.refPoints[3] = P(+so, +lo);
        if (diag) dlog( " → %s cent=(%.0f,%.0f) 长%.0f 宽%.0f @%.0f° REF=[(%d,%d)(%d,%d)(%d,%d)(%d,%d)]\n",
            tag, blob.centroidPixel.x, blob.centroidPixel.y, lng, sht, blob.orientation*RAD2DEG,
            blob.refPoints[0].x, blob.refPoints[0].y, blob.refPoints[1].x, blob.refPoints[1].y,
            blob.refPoints[2].x, blob.refPoints[2].y, blob.refPoints[3].x, blob.refPoints[3].y);
        blobs.push_back(blob);
    };

    if (normal) { buildBlob(pts, "KEEP"); return; }

    // ── 粘连劈半：沿整体长轴中点切开, 两半各当一辆车走原识别流程 ──
    cv::RotatedRect rrAll = cv::minAreaRect(pts);
    cv::Point2f corA[4]; rrAll.points(corA);
    cv::Point2f e1 = corA[1] - corA[0], e2 = corA[2] - corA[1];
    double l1 = cv::norm(e1), l2 = cv::norm(e2);
    cv::Point2f axis = (l1 >= l2) ? e1 * (1.0f/(float)std::max(l1,1.0))
                                  : e2 * (1.0f/(float)std::max(l2,1.0));
    double lngAll = std::max(l1, l2), shtAll = std::min(l1, l2);
    if (lngAll < 1.35 * shtAll) {
        if (diag) dlog( " → REJECT 超限且非双车形(长%.0f 宽%.0f)\n", lngAll, shtAll);
        return;
    }
    std::vector<cv::Point> half1, half2;
    half1.reserve(pts.size()/2); half2.reserve(pts.size()/2);
    for (auto& p : pts) {
        float proj = (p.x - rrAll.center.x) * axis.x + (p.y - rrAll.center.y) * axis.y;
        (proj < 0 ? half1 : half2).push_back(p);
    }
    if (diag) dlog( " → SPLIT 粘连双车(长%.0f) %zu+%zu px\n", lngAll, half1.size(), half2.size());
    buildBlob(half1, "SPLIT½");
    buildBlob(half2, "SPLIT½");
}

void VisionEngine::detectTeamBlobs(const cv::Mat& maskIn,
                                   std::vector<BlobInfo>& blobs) {
    // 形态学闭运算：填补倾斜窄矩形在像素网格上沿边产生的小缝隙，避免同一队标块
    // 碎裂成两小块（碎片面积小、朝向乱——这是"倾斜就检测不到"的另一诱因）。
    // 5×5 闭运算：把偏暗/偏薄的黄块(如 3、5 号)碎成的小片连回一块，避免掉到
    // 面积阈值以下被漏检。只作用于 TEAM 掩码，不会跨到相邻色条。
    // ROI限定(2026-07-27 提帧率): 掩码内容只在场地窗内(buildMasks同ROI), 形态学+CCL+
    // 轮廓全程跑子窗(省~28%像素), 出口把 blob 坐标平移回整幅系——下游逐位不变。
    const bool tbRoi = procRoiExp_.area() > 0;
    const cv::Point tbOff = tbRoi ? procRoiExp_.tl() : cv::Point(0, 0);
    cv::Mat mask;
    // 5×5矩形核(2026-07-27 提帧率): 与椭圆同为"填1-2px缝隙"的闭运算, 但矩形核可分离
    // (行列两次1D)快数倍; 对断缝愈合能力等同(缝隙远小于5px), 仅角部多含1px——面积
    // 差异<4px, 远小于面积阈值余量。
    cv::morphologyEx(tbRoi ? maskIn(procRoiExp_) : maskIn, mask, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)));

    cv::Mat labels, stats, centroids;
    int nLabels = cv::connectedComponentsWithStats(
        mask, labels, stats, centroids, 8, CV_32S, cv::CCL_SPAGHETTI);

    // 噪帧保险(2026-07-24 真机实锤: 增益24 噪点让标签数瞬时110个, 轮廓提取+
    // 逐块几何+逐块日志被拖爆, 视觉 33→41ms)。标签异常多时按 CCL 面积把
    // <24px 的噪点从掩码洗掉再走轮廓——合法队标数百px 不可能误伤; 干净帧
    // (≤12 标签)零开销跳过。
    if (nLabels - 1 > 12) {
        std::vector<uint8_t> keep(nLabels, 0);
        for (int l = 1; l < nLabels; ++l)
            keep[l] = stats.at<int>(l, cv::CC_STAT_AREA) >= 24 ? 255 : 0;
        for (int y = 0; y < mask.rows; ++y) {
            const int* lr = labels.ptr<int>(y);
            uint8_t* mr = mask.ptr<uint8_t>(y);
            for (int x = 0; x < mask.cols; ++x)
                mr[x] = keep[lr[x]];
        }
    }

    // (2026-07-27 提帧率: 曾在此 findContours(mask.clone()) 求轮廓, 但下游 blob 全部
    //  由 labels 扫描构建, 轮廓仅用于诊断行打个数——纯死算(每帧clone+全窗描边), 已删。)
    static int frameId = 0;
    bool diag = (++frameId % 15 == 1);  // 每 15 帧输出一次诊断

    blobs.clear();
    blobs.reserve(nLabels > 0 ? nLabels - 1 : 0);

    if (diag) dlog( "\n═══ [诊断] 帧#%d ═══\n", frameId);
    if (diag) dlog( "Stage3 CCL: %d labels\n", nLabels > 0 ? nLabels - 1 : 0);

    // 逐标签: 收集像素点 → 共用几何构建(classifyBuildTeamBlob, 与稀疏路径同一套)。
    for (int lbl = 1; lbl < nLabels; ++lbl) {
        int area = stats.at<int>(lbl, cv::CC_STAT_AREA);
        int bw = stats.at<int>(lbl, cv::CC_STAT_WIDTH);
        int bh = stats.at<int>(lbl, cv::CC_STAT_HEIGHT);
        // 廉价预门: 面积/外接框超出 正常∪粘连 全域的, 免收点直接弃(与helper判定一致)
        if (area < 5 || area > cfg_.teamBlobMaxArea * 5 / 2 || bw > 90 || bh > 90) {
            if (diag) dlog( "  blob[%d]: area=%d bbox=%dx%d → REJECT(预门)\n", lbl, area, bw, bh);
            continue;
        }

        std::vector<cv::Point> pts;
        pts.reserve(area);
        {
            int y0 = std::max(0, stats.at<int>(lbl, cv::CC_STAT_TOP));
            int y1 = std::min(mask.rows, y0 + bh);
            int x0 = std::max(0, stats.at<int>(lbl, cv::CC_STAT_LEFT));
            int x1 = std::min(mask.cols, x0 + bw);
            for (int yy = y0; yy < y1; ++yy) {
                const int* lrow = labels.ptr<int>(yy);
                for (int xx = x0; xx < x1; ++xx)
                    if (lrow[xx] == lbl) pts.emplace_back(xx, yy);
            }
        }
        classifyBuildTeamBlob(pts, cfg_.teamBlobMinArea, cfg_.teamBlobMaxArea, diag, blobs);
    }

    // ROI出口平移: 子窗坐标 → 整幅坐标(质心/外接框/四识别点), 下游逐位兼容
    if (tbRoi && (tbOff.x != 0 || tbOff.y != 0)) {
        for (auto& b : blobs) {
            b.centroidPixel.x += tbOff.x; b.centroidPixel.y += tbOff.y;
            b.bbox.x += tbOff.x;          b.bbox.y += tbOff.y;
            for (int k = 0; k < 4; ++k) {
                b.refPoints[k].x += tbOff.x; b.refPoints[k].y += tbOff.y;
            }
        }
    }
}

// ═══════════════════════════════════════════════════════════════
//  Stage 4: Simple blobs — opponent & ball
//  Replaces: SeachOppAndBall()
// ═══════════════════════════════════════════════════════════════

void VisionEngine::detectSimpleBlobs(const cv::Mat& mask,
                                     int minArea, int maxArea,
                                     int maxWidth,
                                     std::vector<BlobInfo>& blobs) {
    // ROI限定(2026-07-27 提帧率): 掩码内容只在场地窗内, countNonZero/CCL 跑子窗,
    // 出口平移坐标——省~28%像素×每帧2调用(对手+球)。
    const bool sbRoi = procRoiExp_.area() > 0;
    const cv::Point sbOff = sbRoi ? procRoiExp_.tl() : cv::Point(0, 0);
    const cv::Mat maskV = sbRoi ? mask(procRoiExp_) : mask;
    // 空掩码快速退出：countNonZero 在绝大多数帧都是 0，省掉 CCL 扫描
    if (cv::countNonZero(maskV) == 0) {
        blobs.clear();
        return;
    }

    cv::Mat labels, stats, centroids;
    int nLabels = cv::connectedComponentsWithStats(
        maskV, labels, stats, centroids, 8, CV_32S);
    // 噪帧诊断(2026-07-27): 真机高增益噪点会让标签数爆炸(CCL+过滤被拖爆)——离线
    // 干净PNG测不出。标签异常多时每50帧打一行, 指路"该降增益/收阈值"。
    if (nLabels > 60) {
        static int nzWarn = 0;
        if (++nzWarn % 50 == 1)
            LOGW("VISION", "掩码噪点: CCL标签%d个(正常<10)——增益过高或阈值过宽, 拖慢视觉", nLabels - 1);
    }

    blobs.clear();
    for (int lbl = 1; lbl < nLabels; ++lbl) {
        int area  = stats.at<int>(lbl, cv::CC_STAT_AREA);
        int w     = stats.at<int>(lbl, cv::CC_STAT_WIDTH);
        int h     = stats.at<int>(lbl, cv::CC_STAT_HEIGHT);
        if (area < minArea || area > maxArea) continue;
        if (std::max(w, h) > maxWidth * 5)   continue;

        BlobInfo blob;
        blob.area = area;
        blob.centroidPixel = { centroids.at<double>(lbl, 0) + sbOff.x,
                               centroids.at<double>(lbl, 1) + sbOff.y };
        blob.bbox = cv::Rect(stats.at<int>(lbl, cv::CC_STAT_LEFT) + sbOff.x,
                             stats.at<int>(lbl, cv::CC_STAT_TOP) + sbOff.y, w, h);
        blobs.push_back(blob);
    }
    // Sort by size descending
    std::sort(blobs.begin(), blobs.end(),
              [](const BlobInfo& a, const BlobInfo& b) {
                  return a.area > b.area;
              });
}

// ═══════════════════════════════════════════════════════════════
//  稀疏种子快路径(2026-07-27) — 移植陈旭东原版 IdentifyAll 架构:
//  10px 跳格采种子(FindPixel) + 命中泛洪填充(SearchTeam/SeachOppAndBall)。
//  每帧 ~2.3万像素判定(vs 密集路径160万), 视觉 ~13ms → ~4ms。
//  与密集路径同一套 LUT/阈值/几何(classifyBuildTeamBlob) → 识别行为一致;
//  碎裂/粘连找不齐时由调用方回落密集路径(形态学愈合)兜底。
// ═══════════════════════════════════════════════════════════════

bool VisionEngine::pixelMatches(const cv::Vec3b& p, const ColorThreshold& t) const {
    const int r = p[2], g = p[1], b = p[0];
    const int sum = r + g + b;
    const int iv = sum / 3;
    const int sv = sum ? 100 - (300 * std::min({r, g, b})) / sum : 0;
    int hv;
    if (!hlut_.empty()) {
        hv = hlut_[static_cast<size_t>(r) * 65536 + static_cast<size_t>(g) * 256 + b];
    } else {
        int hh, ss, ii;
        rgbToHSI(r, g, b, hh, ss, ii);
        hv = hh;
    }
    return t.matches(hv, sv, iv);
}

bool VisionEngine::detectSparse(const cv::Mat& det,
                                std::array<cv::Mat, kNumObjectTypes>& masks,
                                std::vector<BlobInfo>& teamBlobs,
                                std::vector<BlobInfo>& oppBlobs,
                                std::vector<BlobInfo>& ballBlobs) {
    constexpr int kGrid = 10;   // 原版 GRIDSIZE=10(1920×1200): 色标~30×15px 必踩中
    const cv::Rect roi = procRoi_.area() > 0 ? procRoi_
                                             : cv::Rect(0, 0, det.cols, det.rows);
    // 访问戳: 整幅 int32, visitId_ 递增即 O(1) "清空"
    if (visitStamp_.rows != det.rows || visitStamp_.cols != det.cols) {
        visitStamp_ = cv::Mat::zeros(det.rows, det.cols, CV_32S);
        visitId_ = 0;
    }
    ++visitId_;

    auto thMatchAll = [](const ColorThreshold& t) {
        return t.h_min <= 0 && t.h_max >= 3600 &&
               t.s_min <= 0 && t.s_max >= 100 &&
               t.i_min <= 0 && t.i_max >= 255;
    };
    const ColorThreshold& tTeam = thresholds_[static_cast<int>(ObjectType::TEAM)];
    const ColorThreshold& tOpp  = thresholds_[static_cast<int>(ObjectType::OPP)];
    const ColorThreshold& tBall = thresholds_[static_cast<int>(ObjectType::BALL)];
    const bool teamOn = !thMatchAll(tTeam);
    const bool oppOn  = !thMatchAll(tOpp);
    const bool ballOn = !thMatchAll(tBall);

    // 泛洪填充(8邻域, 与密集CCL同连通性=同一像素集合)。超上限即中止(阈值失控保护)。
    const cv::Rect roiF = procRoiExp_.area() > 0 ? procRoiExp_ : roi;   // 生长边界(外扩)
    const int xEnd = roiF.x + roiF.width, yEnd = roiF.y + roiF.height;
    // 2026-07-29 比赛实锤(撞我方边界丢车/门将进门丢车): 种子扫描原严格限画框内,
    // 球门内部与边界外沿=种子盲区, 车压过去色块中心一出框就没人扫它。种子改扫
    // 外扩带(roiF=+48px, 含球门口袋); 观众杂色由面积过滤+车号解码把关。
    const int seedXEnd = xEnd, seedYEnd = yEnd;
    std::vector<cv::Point> stk;
    stk.reserve(1024);
    auto flood = [&](int sx, int sy, const ColorThreshold& t, int capArea,
                     std::vector<cv::Point>& pts) -> bool {
        pts.clear();
        stk.clear();
        stk.push_back({sx, sy});
        visitStamp_.at<int32_t>(sy, sx) = visitId_;
        while (!stk.empty()) {
            cv::Point p = stk.back();
            stk.pop_back();
            pts.push_back(p);
            if (static_cast<int>(pts.size()) > capArea) return false;   // 失控
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    if (!dx && !dy) continue;
                    const int nx = p.x + dx, ny = p.y + dy;
                    if (nx < roiF.x || ny < roiF.y || nx >= xEnd || ny >= yEnd) continue;
                    int32_t& st = visitStamp_.at<int32_t>(ny, nx);
                    if (st == visitId_) continue;
                    if (!pixelMatches(det.at<cv::Vec3b>(ny, nx), t)) continue;
                    st = visitId_;
                    stk.push_back({nx, ny});
                }
        }
        return true;
    };

    static int spFrame = 0;
    const bool diag = (++spFrame % 15 == 1) && false;   // 稀疏路诊断默认静默(热路径)

    teamBlobs.clear(); oppBlobs.clear(); ballBlobs.clear();
    sparseOppGeom_.clear();
    std::vector<cv::Point> pts;
    auto simpleBlob = [](const std::vector<cv::Point>& ps) {
        BlobInfo b;
        b.area = static_cast<int>(ps.size());
        b.bbox = cv::boundingRect(ps);
        double sx = 0, sy = 0;
        for (auto& p : ps) { sx += p.x; sy += p.y; }
        b.centroidPixel = { sx / ps.size(), sy / ps.size() };
        return b;
    };

    // ── 暗角补偿(2026-07-28 真机实锤"边角容易丢车": 标定帧四角暗角近黑, 角落亮度
    //    掉约一半, 场中心采的阈值在角落直接掉出强度下限→种子扫不到色块)。
    //    办法: 像素离画幅中心超过0.68×半对角线(=暗角带)时, 改用强度下限×edgeRelax
    //    (默认0.7)的放宽阈值副本判种子与泛洪; H/S不放宽(色相不受暗角影响, 防杂色)。──
    const double erx = det.cols * 0.5, ery = det.rows * 0.5;
    const double erR2 = (erx * erx + ery * ery) * (0.68 * 0.68);
    auto relaxTh = [&](const ColorThreshold& t) {
        ColorThreshold r = t;
        r.i_min = (int)(t.i_min * cfg_.edgeRelax);
        return r;
    };
    const ColorThreshold tTeamE = relaxTh(tTeam), tOppE = relaxTh(tOpp), tBallE = relaxTh(tBall);
    const bool edgeOn = cfg_.edgeRelax < 0.999;
    auto inDarkBand = [&](int x, int y) {
        const double dx = x - erx, dy = y - ery;
        return dx * dx + dy * dy > erR2;
    };

    // ── 跳格种子扫描(原版 IdentifyAll 双层 for + FindPixel) ──
    for (int y = roiF.y; y < seedYEnd; y += kGrid) {
        for (int x = roiF.x; x < seedXEnd; x += kGrid) {
            if (visitStamp_.at<int32_t>(y, x) == visitId_) continue;   // 已属某泛洪块
            const cv::Vec3b& px = det.at<cv::Vec3b>(y, x);
            const bool dk = edgeOn && inDarkBand(x, y);
            const ColorThreshold& uTeam = dk ? tTeamE : tTeam;
            const ColorThreshold& uOpp  = dk ? tOppE  : tOpp;
            const ColorThreshold& uBall = dk ? tBallE : tBall;
            if (oppOn && pixelMatches(px, uOpp)) {
                if (!flood(x, y, uOpp, cfg_.oppBlobMaxArea * 3, pts)) continue;
                const int a = static_cast<int>(pts.size());
                if (a < cfg_.oppBlobMinArea || a > cfg_.oppBlobMaxArea) continue;
                BlobInfo b = simpleBlob(pts);
                if (std::max(b.bbox.width, b.bbox.height) > OPPSIZEXY_DEFAULT * 5) continue;
                oppBlobs.push_back(b);
                // 对手几何blob只在解号帧构建(2026-07-27 提速: 解号每3帧一次, 此前每帧
                // 白建 minAreaRect 几何+补丁——满场60fps的浪费之一)
                if (oppFrameCounter_ % 3 == 0)
                    classifyBuildTeamBlob(pts, cfg_.teamBlobMinArea, cfg_.teamBlobMaxArea,
                                          false, sparseOppGeom_);
            } else if (teamOn && pixelMatches(px, uTeam)) {
                if (!flood(x, y, uTeam, cfg_.teamBlobMaxArea * 3, pts)) continue;
                classifyBuildTeamBlob(pts, cfg_.teamBlobMinArea, cfg_.teamBlobMaxArea,
                                      diag, teamBlobs);
            } else if (ballOn && pixelMatches(px, uBall)) {
                if (!flood(x, y, uBall, cfg_.ballBlobMaxArea * 3, pts)) continue;
                const int a = static_cast<int>(pts.size());
                if (a < cfg_.ballBlobMinArea || a > cfg_.ballBlobMaxArea) continue;
                BlobInfo b = simpleBlob(pts);
                if (std::max(b.bbox.width, b.bbox.height) > BALLSIZEXY_DEFAULT * 5) continue;
                ballBlobs.push_back(b);
            }
        }
    }
    auto byArea = [](const BlobInfo& a, const BlobInfo& b) { return a.area > b.area; };
    std::sort(oppBlobs.begin(), oppBlobs.end(), byArea);
    std::sort(ballBlobs.begin(), ballBlobs.end(), byArea);

    // ── MEMB1/MEMB2 迷你掩码补丁(读号用): 只在 队标/对手 blob 邻域按需分类 ──
    // isBlackDot/judgeColor 只读 MEMB 掩码且只在识别点±2邻域采样 → 补丁(bbox+32px)
    // 全覆盖; 补丁外的陈旧内容永不被读。5车×~110²×2 ≈ 12万判定, ~0.3ms。
    const ColorThreshold& tM1 = thresholds_[static_cast<int>(ObjectType::MEMB1)];
    const ColorThreshold& tM2 = thresholds_[static_cast<int>(ObjectType::MEMB2)];
    const bool m1On = !thMatchAll(tM1), m2On = !thMatchAll(tM2);
    auto ensureMask = [&](ObjectType o) -> cv::Mat& {
        cv::Mat& m = masks[static_cast<int>(o)];
        if (m.rows != det.rows || m.cols != det.cols || m.type() != CV_8UC1)
            m = cv::Mat::zeros(det.rows, det.cols, CV_8UC1);
        return m;
    };
    cv::Mat& m1 = ensureMask(ObjectType::MEMB1);
    cv::Mat& m2 = ensureMask(ObjectType::MEMB2);
    auto patchAround = [&](const cv::Rect& bb) {
        cv::Rect ex(bb.x - 32, bb.y - 32, bb.width + 64, bb.height + 64);
        ex &= cv::Rect(0, 0, det.cols, det.rows);
        for (int yy = ex.y; yy < ex.y + ex.height; ++yy) {
            const cv::Vec3b* row = det.ptr<cv::Vec3b>(yy);
            uint8_t* r1 = m1.ptr<uint8_t>(yy);
            uint8_t* r2 = m2.ptr<uint8_t>(yy);
            for (int xx = ex.x; xx < ex.x + ex.width; ++xx) {
                r1[xx] = (m1On && pixelMatches(row[xx], tM1)) ? 255 : 0;
                r2[xx] = (m2On && pixelMatches(row[xx], tM2)) ? 255 : 0;
            }
        }
    };
    for (const auto& b : teamBlobs)      patchAround(b.bbox);
    for (const auto& b : sparseOppGeom_) patchAround(b.bbox);

    // 找到的队标块数少于上帧识别车数 → 碎裂/粘连疑难帧, 回落密集路径(形态学愈合)
    // Zero recognized cars must trigger recovery, including ID failures with visible blobs.
    // Periodic full scans also recover a missing car while other cars remain visible.
    if(!cfg_.post1442Fixes)
        return static_cast<int>(teamBlobs.size()) >= std::min(lastNumOur_, 5);
    return lastNumOur_ > 0 && visSeq_ % 15 != 0 &&
           static_cast<int>(teamBlobs.size()) >= std::min(lastNumOur_, 5);
}

// ═══════════════════════════════════════════════════════════════
//  Stage 5: Robot identification
//  Replaces: IdentiRobo(), FindBlackID(), FindRobotID(), JudgeColor()
// ═══════════════════════════════════════════════════════════════

// 判"黑/中性"的两个条件：够暗(均值 < kBlackAvgMax) 且 够无色(最大最小通道差
// < kChromaMax)。只靠亮度分不开"暗紫"和"黑"(俩都暗)，但紫是有色的(蓝红明显高
// 于绿)、黑是无色的(三通道接近)，用"色差"这一维不受明暗影响，能稳稳把暗紫挡在
// "黑"之外 —— 暗紫要么被紫 mask 判成紫，要么判不出丢一帧，绝不会误判成别的车。
// 亮度门槛保持原版 80(真黑照常认)，脏活交给色差条件。
static constexpr int kBlackAvgMax = 80;
static constexpr int kChromaMax   = 35;   // 通道极差 ≥ 此值即视为有色，不算黑

bool VisionEngine::isBlackDot(
    const cv::Mat& bgr,
    const std::array<cv::Mat, kNumObjectTypes>& masks,
    cv::Point2i pt) {

    if (pt.x < 2 || pt.y < 2 ||
        pt.x >= bgr.cols - 2 || pt.y >= bgr.rows - 2)
        return false;

    int black = 0, total = 0;
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            int px = pt.x + dx, py = pt.y + dy;
            if (px < 0 || py < 0 || px >= bgr.cols || py >= bgr.rows)
                continue;
            total++;
            bool isM1 = masks[static_cast<int>(ObjectType::MEMB1)]
                            .at<uint8_t>(py, px) > 0;
            bool isM2 = masks[static_cast<int>(ObjectType::MEMB2)]
                            .at<uint8_t>(py, px) > 0;
            if (!isM1 && !isM2) {
                cv::Vec3b pxVal = bgr.at<cv::Vec3b>(py, px);
                const int chroma = std::max({pxVal[0], pxVal[1], pxVal[2]}) -
                                   std::min({pxVal[0], pxVal[1], pxVal[2]});
                if ((pxVal[0] + pxVal[1] + pxVal[2]) / 3 < kBlackAvgMax &&
                    (!cfg_.post1442Fixes || chroma < kChromaMax))
                    black++;
            }
        }
    }
    return (total >= 5) && (black >= 5);
}

// 原版 JudgeColor（FIRADlg.cpp:3237）：某识别点 5×5 窗口内数 MEM1/MEM2/中性像素，
// 每类互斥；≥10 才算数。返回 1=紫(MEM1) 2=绿(MEM2) 0=黑/中性 -1=歧义或空。
static int judgeColor(const cv::Mat& bgr,
                      const std::array<cv::Mat, kNumObjectTypes>& masks,
                      cv::Point2i p) {
    const cv::Mat& m1 = masks[static_cast<int>(ObjectType::MEMB1)];
    const cv::Mat& m2 = masks[static_cast<int>(ObjectType::MEMB2)];
    int c1 = 0, c2 = 0, c0 = 0;
    for (int dy = -2; dy <= 2; ++dy)
        for (int dx = -2; dx <= 2; ++dx) {
            int px = p.x + dx, py = p.y + dy;
            if (px < 0 || py < 0 || px >= m1.cols || py >= m1.rows) continue;
            if (m1.at<uint8_t>(py, px) > 0) c1++;
            else if (m2.at<uint8_t>(py, px) > 0) c2++;
            else {
                const cv::Vec3b& v = bgr.at<cv::Vec3b>(py, px);
                int vmax = std::max({v[0], v[1], v[2]});
                int vmin = std::min({v[0], v[1], v[2]});
                // 够暗且够无色才算黑：暗紫有色(极差大)会被这里挡住，不会误判成黑
                if ((v[0] + v[1] + v[2]) / 3 < kBlackAvgMax && (vmax - vmin) < kChromaMax)
                    c0++;   // 黑/中性
            }
        }
    if (c1 >= 10 && c2 >= 10) return -1;
    if (c1 >= 10) return 1;
    if (c2 >= 10) return 2;
    if (c0 >= 10) return 0;
    return -1;
}

// 稳健版：在锚点附近沿"轴向的垂直方向"散开采几个点，取出现最多的有把握颜色。
// 只朝垂直方向(色条宽度方向)挪，绝不沿上下轴挪 —— 沿轴挪会窜到另一端的色点，
// 把 1/2/4/5 号读错号；垂直挪只是同一色点上多给几次命中机会。
// axis = 该车上下轴(pUp-pDn)，仅用来求垂直方向。
static int judgeColorFan(const cv::Mat& bgr,
                         const std::array<cv::Mat, kNumObjectTypes>& masks,
                         cv::Point2f anchor, cv::Point2f axis) {
    float len = std::sqrt(axis.x * axis.x + axis.y * axis.y);
    cv::Point2f perp(0.f, 0.f);
    if (len > 1e-3f) perp = cv::Point2f(-axis.y / len, axis.x / len);  // 垂直单位向量
    int votes[3] = {0, 0, 0};   // [0]=黑/中性 [1]=紫 [2]=绿
    for (float d = -4.f; d <= 4.f; d += 2.f) {   // 中心 + 左右各 2、4 像素
        cv::Point2i p(cvRound(anchor.x + perp.x * d),
                      cvRound(anchor.y + perp.y * d));
        int c = judgeColor(bgr, masks, p);
        if (c >= 0) votes[c]++;
    }
    int best = -1, bestN = 0;
    for (int c = 0; c < 3; ++c) if (votes[c] > bestN) { bestN = votes[c]; best = c; }
    // 平票(两种颜色票数相同)判为歧义，避免瞎猜
    for (int c = 0; c < 3; ++c) if (c != best && votes[c] == bestN && bestN > 0) return -1;
    return best;
}

int VisionEngine::readRobotID(
    const cv::Mat& bgr,
    const std::array<cv::Mat, kNumObjectTypes>& masks,
    const BlobInfo& blob,
    double& outHeading,
    bool verbose) {

    outHeading = blob.orientation;

    // refPoints: [0,1]=一侧(两端), [2,3]=另一侧(两端)。三条竖条 [色|黄|黑]。
    cv::Point2f P[4];
    for (int k = 0; k < 4; ++k)
        P[k] = cv::Point2f(static_cast<float>(blob.refPoints[k].x),
                           static_cast<float>(blob.refPoints[k].y));
    bool blk[4];
    for (int k = 0; k < 4; ++k) blk[k] = isBlackDot(bgr, masks, blob.refPoints[k]);

    bool sideAblack = blk[0] && blk[1];   // 侧A(0,1)两端都黑
    bool sideBblack = blk[2] && blk[3];   // 侧B(2,3)两端都黑

    // 颜色侧的两个端点，及"中心→颜色侧"的方向(用于固定上/下的手性)
    cv::Point2f e0, e1, colorDir;
    if      (sideBblack && !sideAblack) {   // 黑=B, 色=A(0,1)
        e0 = P[0]; e1 = P[1];
        colorDir = ((P[0] + P[1]) - (P[2] + P[3])) * 0.5f;
    } else if (sideAblack && !sideBblack) { // 黑=A, 色=B(2,3)
        e0 = P[2]; e1 = P[3];
        colorDir = ((P[2] + P[3]) - (P[0] + P[1])) * 0.5f;
    } else {
        if (verbose) dlog(
            "  rID: 中心=(%.0f,%.0f) area=%d blk=[%d%d%d%d] 定不了黑条侧 → -1\n",
            blob.centroidPixel.x, blob.centroidPixel.y, (int)blob.area,
            blk[0], blk[1], blk[2], blk[3]);
        return -1;
    }

    // 固定手性定"上/下"：让(颜色侧方向, 上方向)成右手系(cross>0)——与长轴 180°
    // 方向歧义无关。若整体 1↔2、4↔5 又反了，把下面 cr>0 改成 cr<0 即可。
    cv::Point2f uv = e0 - e1;   // e0→e1 的反向(即 e1→e0)
    double cr = static_cast<double>(colorDir.x) * uv.y - static_cast<double>(colorDir.y) * uv.x;
    cv::Point2f pUp, pDn;
    if (cr < 0) { pUp = e0; pDn = e1; } else { pUp = e1; pDn = e0; }   // 手性:实测定为 cr<0

    cv::Point2f axis = pUp - pDn;   // 上下轴，散点只朝其垂直方向挪
    int a = judgeColorFan(bgr, masks, pUp, axis);  // 上
    int b = judgeColorFan(bgr, masks, pDn, axis);  // 下
    int id = -1;
    // 原版编码表：(上,下) (0,1)→1号 (1,0)→2号 (1,1)→3号 (0,2)→4号 (2,0)→5号
    if      (a == 0 && b == 1) id = 0;
    else if (a == 1 && b == 0) id = 1;
    else if (a == 1 && b == 1) id = 2;
    else if (a == 0 && b == 2) id = 3;
    else if (a == 2 && b == 0) id = 4;

    if (id >= 0) {
        // 朝向 = 从"下"指向"上"的方向(完整 0-360°，已被色/黑不对称定死，不再歧义)
        cv::Point2f up = pUp - pDn;
        outHeading = std::atan2(static_cast<double>(up.y), static_cast<double>(up.x));
    }
    if (verbose)
        dlog("  rID: 中心=(%.0f,%.0f) area=%d blk=[%d%d%d%d] (a,b)=(%d,%d) → %s 朝向=%.0f°\n",
             blob.centroidPixel.x, blob.centroidPixel.y, (int)blob.area,
             blk[0], blk[1], blk[2], blk[3], a, b,
             id >= 0 ? (std::to_string(id + 1) + "号").c_str() : "-1",
             outHeading * RAD2DEG);
    return id;
}

void VisionEngine::identifyRobots(
    const cv::Mat& bgr,
    const std::array<cv::Mat, kNumObjectTypes>& masks,
    std::vector<BlobInfo>& teamBlobs,
    std::array<Pose2D, 5>& robots,
    std::array<Vec2, 5>& pixels,
    std::array<int, 5>& ids,
    int& numFound) {

    numFound = 0;
    exclN_ = 0;   // 本帧场外剔除清单重置(画面灰显用)

    if (cfg_.idByVerticalPosition) {
        // ── 按垂直位置从下到上编号（车已按 1-5 顺序摆好）──
        // 取面积最大的前 5 个队标块，按图像 y 从大到小排序：
        // 图像 y 向下增大，y 最大 = 画面最下方 = 场地最下 = 1 号车。
        // 若你的相机装反导致上下颠倒，把下面的比较反过来即可。
        std::vector<BlobInfo> cand = teamBlobs;
        std::sort(cand.begin(), cand.end(),
                  [](const BlobInfo& a, const BlobInfo& b) {
                      return a.area > b.area;   // 先按面积挑出真正的队标块
                  });
        if (cand.size() > 5) cand.resize(5);
        std::sort(cand.begin(), cand.end(),
                  [](const BlobInfo& a, const BlobInfo& b) {
                      return a.centroidPixel.y > b.centroidPixel.y;  // 下→上
                  });
        for (const auto& blob : cand) {
            Vec2 w = pixelToWorldElevated(cv::Point2f(
                static_cast<float>(blob.centroidPixel.x),
                static_cast<float>(blob.centroidPixel.y)), 7.5);
            robots[numFound] = Pose2D{w.x, w.y, blob.orientation};
            pixels[numFound] = blob.centroidPixel;
            ids[numFound]    = numFound;   // 0..4 → 显示为 1..5
            numFound++;
        }
        return;
    }

    // ── 色标点解码 ──
    // 先对所有 blob 读号，同一 ID 多检时仅保留面积最大的（消除色块碎片化
    // 导致的重复检测），然后按 ID 顺序（不是面积顺序）填入输出数组。
    // 纯色标解码：每辆车每帧各读各的标签(黑点定向+颜色)，号跟着车走——
    // 移动、调换顺序都不受影响。不做任何按位置的推断/记忆(那会在换位时贴错号)。
    static int idSumFrame = 0;
    bool diagSum = (++idSumFrame % 15 == 1);
    if (diagSum) dlog("--- 帧 %d：%d 个队标块 ---\n", idSumFrame, (int)teamBlobs.size());

    std::array<int, 5> bestIdx;
    std::array<double, 5> bestArea;
    bestIdx.fill(-1);
    bestArea.fill(0.0);
    std::vector<double> blobHeading(teamBlobs.size(), 0.0);  // 每块解算出的 360° 朝向
    for (size_t i = 0; i < teamBlobs.size(); ++i) {
        double hd = teamBlobs[i].orientation;
        int id = readRobotID(bgr, masks, teamBlobs[i], hd, diagSum);
        blobHeading[i] = hd;
        if (id < 0 || id >= 5) continue;
        if (teamBlobs[i].area > bestArea[id]) {
            bestIdx[id]  = static_cast<int>(i);
            bestArea[id] = teamBlobs[i].area;
        }
    }

    for (int id = 0; id < 5 && numFound < 5; ++id) {
        if (bestIdx[id] < 0) {
            if (diagSum) dlog( "  ID%d: 未检测到\n", id);
            continue;
        }
        const auto& blob = teamBlobs[bestIdx[id]];
        double heading = blobHeading[bestIdx[id]];   // 已解算的 360° 朝向
        Vec2 w = pixelToWorldElevated(cv::Point2f(
            static_cast<float>(blob.centroidPixel.x),
            static_cast<float>(blob.centroidPixel.y)), 7.5);
        // 场外过滤(2026-07-21 用户实锤: 拿出场外的备用车不得进策略)。烘焙表把
        // 场外像素精确钳到场界(np.clip 逐位=0/220/180) → 边界签名(距边<0.2cm)
        // =场外; 豁免球门口(x 压门线且 y∈门宽带 65-115)——冲进球门属比赛行为。
        // ★2秒滞回(2026-07-21 二版, 真机 200 次误杀实锤): 车顶视差会把边缘活动
        // 车瞬时推出场界, 立即过滤=丢车。改为连续钳制 50 帧(2s)才判"停放场外",
        // 离开边界立即复位——活动车瞬时贴边不再误杀, 场外停车照样剔除。
        // 无标定(表空=像素直通)不过滤, 防误伤合成测试与裸跑。
        if (!cfg_.groundMap.empty()) {
            // 裙边裁决(2026-07-21 契约修订, 用户方案): 新烘焙表保留场外 ±30cm
            // 真实距离——超出场界 6cm(半车宽3.75+视差余量)物理上不可能是场内车,
            // 立即判停放场外; 球门带(y∈65-115)放宽到 20cm 容车冲进球门。
            const bool inGoalBand = w.y > 65.0 && w.y < 115.0;
            const double xLo = inGoalBand ? -20.0 : -6.0;
            const double xHi = inGoalBand ? 240.0 : 226.0;
            if (w.x < xLo || w.x > xHi || w.y < -6.0 || w.y > 186.0) {
                if (diagSum) dlog("  ID%d→%d号车 世界=(%.1f,%.1f) 像素=(%.0f,%.0f) "
                                  "场外裙边, 不进策略\n", id, id + 1, w.x, w.y,
                                  blob.centroidPixel.x, blob.centroidPixel.y);
                if (exclN_ < 5) {
                    exclW_[exclN_] = Pose2D{w.x, w.y, heading};
                    exclP_[exclN_] = { blob.centroidPixel.x, blob.centroidPixel.y };
                    exclId_[exclN_] = id;
                    ++exclN_;
                }
                continue;
            }
            // 旧表兼容(钳到场界的存量 bin): 精确压界签名 + 2s 滞回。
            // 新表下贴边车读真实值(非精确 0/220), 此路径不会触发。
            const bool eX = w.x < 0.2 || w.x > 219.8;
            const bool eY = w.y < 0.2 || w.y > 179.8;
            const bool goalMouth = eX && !eY && inGoalBand;
            if ((eX || eY) && !goalMouth) {
                if (outFieldStreak_[id] < 1000) ++outFieldStreak_[id];
                if (outFieldStreak_[id] > 50) {
                    if (diagSum) dlog("  ID%d→%d号车 世界=(%.1f,%.1f) 持续钳制%d帧, "
                                      "判停放场外, 不进策略\n",
                                      id, id + 1, w.x, w.y, outFieldStreak_[id]);
                    if (exclN_ < 5) {
                        exclW_[exclN_] = Pose2D{w.x, w.y, heading};
                        exclP_[exclN_] = { blob.centroidPixel.x, blob.centroidPixel.y };
                        exclId_[exclN_] = id;
                        ++exclN_;
                    }
                    continue;
                }
            } else {
                outFieldStreak_[id] = 0;
            }
            // 通过裁决 → 钳回场内: 策略消费的数值域与旧契约逐位一致(金标)
            w.x = std::clamp(w.x, 0.0, 220.0);
            w.y = std::clamp(w.y, 0.0, 180.0);
        }
        if (diagSum) dlog(
            "  ID%d→%d号车 像素=(%.0f,%.0f) 世界=(%.1f,%.1f) 朝向=%.0f° area=%d\n",
            id, id + 1, blob.centroidPixel.x, blob.centroidPixel.y,
            w.x, w.y, heading * RAD2DEG, (int)blob.area);
        robots[numFound] = Pose2D{w.x, w.y, heading};
        pixels[numFound] = blob.centroidPixel;
        ids[numFound]    = id;
        numFound++;
    }
    if (diagSum) dlog( "识别结果: %d/5 辆车\n", numFound);
}

// Stage 5b(2026-07-20): 对手编号+朝向解码。identifyRobots 的对手版——同一套
// readRobotID(黑条定向+色点读号, 编码表相同), 同 ID 多检保留面积最大。
// 独立支线: 结果只进画面叠加与 DataRecorder(逐对手行为库原料), 策略消费的
// opponents[](detectSimpleBlobs+跟踪器)原样不动。
void VisionEngine::identifyOpponents(
    const cv::Mat& bgr,
    const std::array<cv::Mat, kNumObjectTypes>& masks,
    std::vector<BlobInfo>& oppBlobs,
    std::array<Pose2D, 5>& oppWorld,
    std::array<Vec2, 5>& oppPixels,
    std::array<int, 5>& oppIds,
    int& numFound) {

    numFound = 0;
    static int oppSumFrame = 0;
    bool diagSum = (++oppSumFrame % 15 == 1);

    std::array<int, 5> bestIdx;
    std::array<double, 5> bestArea;
    bestIdx.fill(-1);
    bestArea.fill(0.0);
    std::vector<double> blobHeading(oppBlobs.size(), 0.0);
    for (size_t i = 0; i < oppBlobs.size(); ++i) {
        double hd = oppBlobs[i].orientation;
        int id = readRobotID(bgr, masks, oppBlobs[i], hd, false);
        blobHeading[i] = hd;
        if (id < 0 || id >= 5) continue;
        if (oppBlobs[i].area > bestArea[id]) {
            bestIdx[id]  = static_cast<int>(i);
            bestArea[id] = oppBlobs[i].area;
        }
    }
    for (int id = 0; id < 5 && numFound < 5; ++id) {
        if (bestIdx[id] < 0) continue;
        const auto& blob = oppBlobs[bestIdx[id]];
        Vec2 w = pixelToWorldElevated(cv::Point2f(
            static_cast<float>(blob.centroidPixel.x),
            static_cast<float>(blob.centroidPixel.y)), 7.5);
        oppWorld[numFound]  = Pose2D{w.x, w.y, blobHeading[bestIdx[id]]};
        oppPixels[numFound] = blob.centroidPixel;
        oppIds[numFound]    = id;
        numFound++;
    }
    if (diagSum && numFound > 0)
        dlog("对手解码: %d/5 台带号(编号方式与我方相同)\n", numFound);
}

// ═══════════════════════════════════════════════════════════════
//  Stage 6: Data association (nearest-neighbor)
//  Replaces: RobotInforFilter()
// ═══════════════════════════════════════════════════════════════

void VisionEngine::associateWithHistory(
    const std::vector<BlobInfo>& /*blobs*/,
    std::array<Pose2D, 5>& robots,
    std::array<int, 5>& ids,
    int& numFound) {

    // TODO: Full nearest-neighbor with distance gate ±30 cm.
    // For now this is a direct pass-through.
    (void)robots; (void)ids; (void)numFound;
}

// ═══════════════════════════════════════════════════════════════
//  Stage 7: Ball occlusion recovery
//  Replaces: BallPosFilter()
// ═══════════════════════════════════════════════════════════════

void VisionEngine::guessBallFromRobots(
    const std::array<Pose2D, 5>& ourRobots, int numOur,
    const std::array<Vec2, 5>& oppRobots, int numOpp,
    Vec2& ball, bool& visible) {

    if (visible) { prevBall_ = ball; prevBallValid_ = true; return; }
    if (!prevBallValid_) return;

    std::vector<Vec2> nearby;
    for (int i = 0; i < numOur; ++i) {
        if (ourRobots[i].position().distTo(prevBall_) < 10.0) {
            double t = ourRobots[i].theta;
            nearby.push_back({ourRobots[i].x + 5.0 * std::cos(t),
                              ourRobots[i].y + 5.0 * std::sin(t)});
        }
    }
    for (int i = 0; i < numOpp; ++i) {
        if (oppRobots[i].distTo(prevBall_) < 10.0)
            nearby.push_back(oppRobots[i]);
    }
    if (nearby.size() == 1) { ball = nearby[0]; visible = true; }
    else if (nearby.size() >= 2) {
        Vec2 sum{0,0};
        for (auto& p : nearby) sum = sum + p;
        ball = sum / static_cast<double>(nearby.size());
        visible = true;
    }
}

// ═══════════════════════════════════════════════════════════════
//  Stage 8: Kalman filter (placeholder)
// ═══════════════════════════════════════════════════════════════

void VisionEngine::updateKalman(
    const std::array<Pose2D, 5>& robots,
    const std::array<Vec2, 5>& opponents,
    const Vec2& ball) {
    // TODO: Implement Kalman tracking
    (void)robots; (void)opponents; (void)ball;
}

// ═══════════════════════════════════════════════════════════════
//  Pixel → World coordinate
// ═══════════════════════════════════════════════════════════════

// 高目标视差修正: 相机拍到的是目标顶面, 其地面投影被推离天底点(推离量 =
// 距天底距离 × 目标高/相机高)。真位置 = 天底 + (读数-天底)×(H-h)/H。
// 未启用(camH=0)或无标定时原样返回——逐位保持历史行为。
Vec2 VisionEngine::pixelToWorldElevated(cv::Point2f pixel, double objH) const {
    Vec2 w = pixelToWorld(pixel);
    const double H = cfg_.parallaxCamH;
    if (H > objH * 2.0 && !cfg_.groundMap.empty()) {
        const double k = (H - objH) / H;
        w.x = nadir_.x + (w.x - nadir_.x) * k;
        w.y = nadir_.y + (w.y - nadir_.y) * k;
    }
    return w;
}

Vec2 VisionEngine::pixelToWorld(cv::Point2f pixel) const {
    if (cfg_.groundMap.empty())
        return {static_cast<double>(pixel.x), static_cast<double>(pixel.y)};
    // 自动回正(2026-07-24): 相机被碰后位姿偏移 T(当前像素 = T·标定像素),
    // 查表前先过 T⁻¹ 折回标定时刻的像素系——世界坐标即刻恢复正确。
    // T 由 estimateAutoAlign 在线求解(签名点 vs 实时白线, 带安全闸)。
    if (alignValid_) {
        const double px = pixel.x, py = pixel.y;
        pixel.x = static_cast<float>(alignInv_[0][0] * px + alignInv_[0][1] * py + alignInv_[0][2]);
        pixel.y = static_cast<float>(alignInv_[1][0] * px + alignInv_[1][1] * py + alignInv_[1][2]);
    }
    int x = static_cast<int>(pixel.x);
    int y = static_cast<int>(pixel.y);
    if (x < 0 || y < 0 || x >= cfg_.groundMap.cols || y >= cfg_.groundMap.rows)
        return {pixel.x, pixel.y};
    cv::Vec2f w = cfg_.groundMap.at<cv::Vec2f>(y, x);
    return {w[0], w[1]};
}

// ═══════════════════════════════════════════════════════════════
//  自动回正(2026-07-24): 相机线被碰 → 白线整体平移/旋转 → 拿标定签名点在
//  实时白线的距离变换图上做多尺度网格搜索, 求相似变换 T(无缩放: 高度不变)。
//  安全闸: 残差≤1.6半清像素 + 内点≥60% + 包络±50px/±8° + 连续两次一致。
// ═══════════════════════════════════════════════════════════════

void VisionEngine::setAlignSignature(const std::vector<cv::Point2f>& pts) {
    alignSig_ = pts;
    alignValid_ = false;
    alignPend_ = false;
    alignDx_ = alignDy_ = alignDeg_ = 0;
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) {
            alignFwd_[r][c] = (r == c) ? 1.0 : 0.0;
            alignInv_[r][c] = (r == c) ? 1.0 : 0.0;
        }
}

bool VisionEngine::alignForward(double M[2][3]) const {
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) M[r][c] = alignFwd_[r][c];
    return alignValid_;
}

void VisionEngine::setAlignCorrection(const double M[2][3], double dx, double dy, double deg) {
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) alignFwd_[r][c] = M[r][c];
    cv::Mat TfM(2, 3, CV_64F, &alignFwd_[0][0]), TiM;
    cv::invertAffineTransform(TfM, TiM);
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) alignInv_[r][c] = TiM.at<double>(r, c);
    alignDx_ = dx; alignDy_ = dy; alignDeg_ = deg;
    alignValid_ = !(std::fabs(dx) < 1.5 && std::fabs(dy) < 1.5 && std::fabs(deg) < 0.15);
    if (alignValid_) {
        nadir_ = pixelToWorld(cv::Point2f(960.0f, 600.0f));
        LOGI("VISION", "回正修正已从档案恢复: Δx=%+.1f Δy=%+.1f Δθ=%+.2f°(后续签名对照照常复核)",
             dx, dy, deg);
    }
}

int VisionEngine::estimateAutoAlign(const cv::Mat& bgr) {
    if (alignSig_.size() < 100 || bgr.empty() || bgr.type() != CV_8UC3) return 0;
    // 半分辨率白线掩码 → 距离变换(dt=0 在线上)
    cv::Mat half, gray, th, mask, dt;
    cv::resize(bgr, half, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
    cv::cvtColor(half, gray, cv::COLOR_BGR2GRAY);
    cv::morphologyEx(gray, th, cv::MORPH_TOPHAT,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(15, 15)));
    cv::threshold(th, mask, 23, 255, cv::THRESH_BINARY);
    cv::Mat notLine;
    cv::bitwise_not(mask, notLine);
    cv::distanceTransform(notLine, dt, cv::DIST_L2, 3);
    // 签名抽样(≤250点, 半分辨率)
    std::vector<cv::Point2f> sig;
    const size_t step = std::max<size_t>(1, alignSig_.size() / 250);
    for (size_t i = 0; i < alignSig_.size(); i += step)
        sig.push_back({alignSig_[i].x * 0.5f, alignSig_[i].y * 0.5f});
    const cv::Point2f ctr(static_cast<float>(dt.cols) / 2.0f,
                          static_cast<float>(dt.rows) / 2.0f);
    auto score = [&](double deg, double tx, double ty, double* inlier) {
        const double a = deg * CV_PI / 180.0, ca = std::cos(a), sa = std::sin(a);
        double sum = 0; int in = 0, n = 0;
        for (const auto& q : sig) {
            const double rx = q.x - ctr.x, ry = q.y - ctr.y;
            const int x = static_cast<int>(ctr.x + ca * rx - sa * ry + tx);
            const int y = static_cast<int>(ctr.y + sa * rx + ca * ry + ty);
            if (x < 0 || y < 0 || x >= dt.cols || y >= dt.rows) { sum += 8.0; ++n; continue; }
            const double d = std::min(8.0, static_cast<double>(dt.at<float>(y, x)));
            sum += d; ++n;
            if (d < 2.0) ++in;
        }
        if (inlier) *inlier = n ? static_cast<double>(in) / n : 0.0;
        return n ? sum / n : 99.0;
    };
    // 粗→精网格搜索(半清px): θ±8°/1°, t±24/4 → θ±1/0.25, t±4/1
    double bDeg = 0, bTx = 0, bTy = 0, bS = 1e9;
    for (double d = -8; d <= 8.01; d += 1)
        for (double tx = -24; tx <= 24.01; tx += 4)
            for (double ty = -24; ty <= 24.01; ty += 4) {
                const double s = score(d, tx, ty, nullptr);
                if (s < bS) { bS = s; bDeg = d; bTx = tx; bTy = ty; }
            }
    const double cDeg = bDeg, cTx = bTx, cTy = bTy;
    for (double d = cDeg - 1; d <= cDeg + 1.01; d += 0.25)
        for (double tx = cTx - 4; tx <= cTx + 4.01; tx += 1)
            for (double ty = cTy - 4; ty <= cTy + 4.01; ty += 1) {
                const double s = score(d, tx, ty, nullptr);
                if (s < bS) { bS = s; bDeg = d; bTx = tx; bTy = ty; }
            }
    double inRatio = 0;
    bS = score(bDeg, bTx, bTy, &inRatio);
    if (bS > 1.6 || inRatio < 0.60) return 0;            // 证据不足(遮挡多/线太脏)

    // ── 二段·ICP仿射精化(2026-07-24 用户点破: 相机线被拽通常带俯仰/偏航,
    // 透视变化让"旋转+平移"吃不满)。相似解作初值 → 每个签名点就近配白线
    // 像素 → RANSAC 全仿射(6DOF, 含尺度/剪切≤5% 吸收微倾斜)。──
    const double a0 = bDeg * CV_PI / 180.0, c0 = std::cos(a0), s0 = std::sin(a0);
    cv::Matx23d Th(c0, -s0, ctr.x - c0 * ctr.x + s0 * ctr.y + bTx,
                   s0,  c0, ctr.y - s0 * ctr.x - c0 * ctr.y + bTy);   // 半清相似解
    {
        std::vector<cv::Point2f> src, dst;
        for (const auto& q : sig) {
            const float tx = static_cast<float>(Th(0, 0) * q.x + Th(0, 1) * q.y + Th(0, 2));
            const float ty = static_cast<float>(Th(1, 0) * q.x + Th(1, 1) * q.y + Th(1, 2));
            int bx = -1, by = -1; double bd = 1e9;
            for (int oy = -6; oy <= 6; ++oy)
                for (int ox = -6; ox <= 6; ++ox) {
                    const int x = static_cast<int>(tx) + ox, y = static_cast<int>(ty) + oy;
                    if (x < 0 || y < 0 || x >= mask.cols || y >= mask.rows) continue;
                    if (!mask.at<uint8_t>(y, x)) continue;
                    const double d = ox * ox + oy * oy;
                    if (d < bd) { bd = d; bx = x; by = y; }
                }
            if (bx >= 0) { src.push_back(q); dst.push_back({static_cast<float>(bx),
                                                            static_cast<float>(by)}); }
        }
        if (src.size() >= 80) {
            cv::Mat inl;
            cv::Mat A = cv::estimateAffine2D(src, dst, inl, cv::RANSAC, 1.5);
            if (!A.empty()) {
                cv::Matx23d Ta(A.at<double>(0,0), A.at<double>(0,1), A.at<double>(0,2),
                               A.at<double>(1,0), A.at<double>(1,1), A.at<double>(1,2));
                // 尺度/剪切包络(列范数∈[0.95,1.05], 列夹角偏差≤0.05): 高度没变,
                // 大尺度=伪解; 微倾斜的透视残留恰在此范围内。
                const double n0 = std::hypot(Ta(0,0), Ta(1,0));
                const double n1 = std::hypot(Ta(0,1), Ta(1,1));
                const double sh = std::fabs(Ta(0,0)*Ta(0,1) + Ta(1,0)*Ta(1,1)) / (n0 * n1);
                if (n0 > 0.95 && n0 < 1.05 && n1 > 0.95 && n1 < 1.05 && sh < 0.05) {
                    // 用DT复核仿射解(度量口径与相似解一致)
                    double sum = 0; int in = 0, n = 0;
                    for (const auto& q : sig) {
                        const int x = static_cast<int>(Ta(0,0)*q.x + Ta(0,1)*q.y + Ta(0,2));
                        const int y = static_cast<int>(Ta(1,0)*q.x + Ta(1,1)*q.y + Ta(1,2));
                        double d = 8.0;
                        if (x >= 0 && y >= 0 && x < dt.cols && y < dt.rows)
                            d = std::min(8.0, static_cast<double>(dt.at<float>(y, x)));
                        sum += d; ++n; if (d < 2.0) ++in;
                    }
                    const double sA = n ? sum / n : 99.0;
                    const double inA = n ? static_cast<double>(in) / n : 0.0;
                    if (sA <= bS + 0.05 && inA >= 0.60) { Th = Ta; bS = sA; inRatio = inA; }
                }
            }
        }
    }
    // 半清 → 全清: 线性部不变, 平移×2
    cv::Matx23d Tf(Th(0,0), Th(0,1), Th(0,2) * 2.0,
                   Th(1,0), Th(1,1), Th(1,2) * 2.0);
    // 诊断参数: 全清画面中心的位移 + 线性部旋转角
    const double cx = 960.0, cy = 600.0;
    const double dx = Tf(0,0)*cx + Tf(0,1)*cy + Tf(0,2) - cx;
    const double dy = Tf(1,0)*cx + Tf(1,1)*cy + Tf(1,2) - cy;
    const double degT = std::atan2(Tf(1,0), Tf(0,0)) * 180.0 / CV_PI;
    if (std::fabs(dx) > 50.0 || std::fabs(dy) > 50.0 || std::fabs(degT) > 8.0) {
        alignPend_ = false;
        return -1;                                       // 被撞太狠, 请人工重标
    }
    // 双确认: 连续两次估计一致才生效(防单帧遮挡伪解)
    if (!alignPend_ || std::fabs(dx - pendDx_) > 3.0 ||
        std::fabs(dy - pendDy_) > 3.0 || std::fabs(degT - pendDeg_) > 0.4) {
        alignPend_ = true;
        pendDx_ = dx; pendDy_ = dy; pendDeg_ = degT;
        return 1;                                        // 候选已记, 等下次复核
    }
    alignPend_ = false;
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) alignFwd_[r][c] = Tf(r, c);
    cv::Mat TfM(2, 3, CV_64F, &alignFwd_[0][0]), TiM;
    cv::invertAffineTransform(TfM, TiM);
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) alignInv_[r][c] = TiM.at<double>(r, c);
    const bool identity = std::fabs(dx) < 1.5 && std::fabs(dy) < 1.5 && std::fabs(degT) < 0.15;
    alignValid_ = !identity;
    alignDx_ = dx; alignDy_ = dy; alignDeg_ = degT;
    if (alignValid_) {
        nadir_ = pixelToWorld(cv::Point2f(960.0f, 600.0f));   // 天底随修正刷新
        LOGW("VISION", "自动回正生效: Δx=%+.1fpx Δy=%+.1fpx Δθ=%+.2f° (仿射, 残差%.1f 内点%.0f%%)"
             "——世界坐标已按新相机位姿折算, 建议赛后仍重新一键标定",
             dx, dy, degT, bS, inRatio * 100);
    } else {
        LOGI("VISION", "自动回正: 偏移在噪声内(Δ%.1f,%.1f,%.2f°), 维持恒等", dx, dy, degT);
    }
    return 1;
}

// ═══════════════════════════════════════════════════════════════
//  MAIN process() entry point
// ═══════════════════════════════════════════════════════════════

VisionResult VisionEngine::process(const cv::Mat& rawBayer,
                                    const cv::Mat& rgbFrame) {
    VisionResult result;
    if (!initialized_) return result;

    // 视觉分段秒表(2026-07-27 提帧率: 环45ms中视觉33ms独大, 逐段找热点)。
    // 默认开(每100帧聚合打一行≈4秒一行, 开销可忽略); FIRA_NOVISPERF=1 关。
    static const bool kVisPerf = std::getenv("FIRA_NOVISPERF") == nullptr;
    auto tick = [] { return std::chrono::steady_clock::now(); };
    auto msBetween = [](auto a, auto b) {
        return std::chrono::duration<double, std::milli>(b - a).count(); };
    auto t0 = tick();

    try {
    // Stage 1: Demosaic
    cv::Mat bgr = rgbFrame.empty() ? demosaic(rawBayer) : rgbFrame;
    if (bgr.empty()) return result;

    // 异常尺寸帧闸门(2026-07-28 02:10 真机第二次炸session实锤: 相机偶发异常尺寸帧,
    // 旧序=降噪先用上一帧画框开子窗→Mat断言; 即便躲过, 尺寸不符的帧对标定查表
    // 也全是毒数据)。与标定图不符→整帧丢弃, 上游按"丢帧"处理(缺车保护接管)。
    if (!cfg_.groundMap.empty() &&
        (bgr.cols != cfg_.groundMap.cols || bgr.rows != cfg_.groundMap.rows)) {
        static int oddCnt = 0;
        if (++oddCnt % 50 == 1)
            LOGW("VISION", "异常尺寸帧 %dx%d(标定 %dx%d), 整帧丢弃(累计%d)",
                 bgr.cols, bgr.rows, cfg_.groundMap.cols, cfg_.groundMap.rows, oddCnt);
        return result;
    }
    // ROI钳制前移(2026-07-28: 必须先于降噪——旧序降噪用stale画框开子窗=02:10炸点)
    if (procRoiBase_.area() > 0)
        procRoi_ = procRoiBase_ & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (procRoi_.empty())
        procRoi_ = cv::Rect(0, 0, bgr.cols, bgr.rows);
    procRoiExp_ = (cv::Rect(procRoi_.x - 48, procRoi_.y - 48,
                            procRoi_.width + 96, procRoi_.height + 96)
                   & cv::Rect(0, 0, bgr.cols, bgr.rows));

    // Stage 1.5: 检测用降噪 —— 只降【检测】图(det),显示帧(bgr,已在UI层setFrame)不动。
    // 高增益噪点会让色点/黑条读数逐帧跳(1/3闪)；中值滤波抹平椒盐噪点,稳住 mask 与
    // readRobotID 的采样。核越大越稳但越糊色点,默认3温和。关闭(0/1)时零拷贝共享 bgr。
    cv::Mat det;
    const bool roiOn = procRoi_.area() > 0;
    if (cfg_.denoiseKernel >= 3 && (cfg_.denoiseKernel % 2) == 1) {
        if (roiOn) {
            // ROI限定降噪(2026-07-24 提速; 2026-07-27 免clone): 持久缓冲替代每帧
            // bgr.clone()(7MB分配+全幅拷贝)。首帧全幅拷底, 之后只刷 ROI+32px 边距带
            // (覆盖贴窗沿 blob 的 refPoints 采样), 带外陈旧但下游永不读。
            if (detBuf_.size() != bgr.size() || detBuf_.type() != bgr.type())
                bgr.copyTo(detBuf_);                       // 首帧/变尺寸: 全幅拷底
            cv::Rect ex = procRoi_;
            ex.x = std::max(0, ex.x - 32); ex.y = std::max(0, ex.y - 32);
            ex.width  = std::min(bgr.cols - ex.x, ex.width  + 64);
            ex.height = std::min(bgr.rows - ex.y, ex.height + 64);
            bgr(ex).copyTo(detBuf_(ex));                   // 只刷窗+边距带
            cv::Mat tmp;
            cv::medianBlur(detBuf_(procRoi_), tmp, cfg_.denoiseKernel);
            tmp.copyTo(detBuf_(procRoi_));
            det = detBuf_;
        } else {
            cv::medianBlur(bgr, det, cfg_.denoiseKernel);
        }
    } else {
        det = bgr;
    }
    auto t1 = tick();   // ← denoise(clone+medianBlur) 段

    // ── Stage 2+3 混合(2026-07-27 稀疏快路径): 先走原版式跳格种子+泛洪(~2-4ms);
    // 找到的队标块少于上帧识别数(碎裂/粘连疑难帧)→当帧回落密集路径(掩码+形态学+CCL,
    // ~13ms)兜底。两路共用同一套 LUT/阈值/几何 → 识别行为一致。──
    std::array<cv::Mat, kNumObjectTypes>& masks = maskBuf_;
    std::vector<BlobInfo> teamBlobs, oppBlobs, ballBlobs;
    const bool sparseOk = cfg_.sparseFast &&
                          detectSparse(det, masks, teamBlobs, oppBlobs, ballBlobs);
    auto t2 = tick();   // ← 稀疏种子段(回落帧此段仍计入其已花时间)
    if (!sparseOk) {
        teamBlobs.clear(); oppBlobs.clear(); ballBlobs.clear();
        buildMasks(det, masks, procRoiExp_);
        // 空场自适应并行: OPP掩码有实质内容才值得开线程(spawn有毫秒级开销)
        const cv::Mat oppMaskV = procRoi_.area() > 0
            ? masks[static_cast<int>(ObjectType::OPP)](procRoi_)
            : masks[static_cast<int>(ObjectType::OPP)];
        const bool oppHeavy = cv::countNonZero(oppMaskV) > 300;
        std::future<void> futOpp;
        if (oppHeavy)
            futOpp = std::async(std::launch::async, [&] {
                detectSimpleBlobs(masks[static_cast<int>(ObjectType::OPP)],
                                  cfg_.oppBlobMinArea, cfg_.oppBlobMaxArea,
                                  OPPSIZEXY_DEFAULT, oppBlobs); });
        detectTeamBlobs(masks[static_cast<int>(ObjectType::TEAM)], teamBlobs);
        detectSimpleBlobs(masks[static_cast<int>(ObjectType::BALL)],
                          cfg_.ballBlobMinArea, cfg_.ballBlobMaxArea,
                          BALLSIZEXY_DEFAULT, ballBlobs);
        if (oppHeavy) futOpp.wait();
        else detectSimpleBlobs(masks[static_cast<int>(ObjectType::OPP)],
                               cfg_.oppBlobMinArea, cfg_.oppBlobMaxArea,
                               OPPSIZEXY_DEFAULT, oppBlobs);
    }
    auto t3 = tick();   // ← 密集回落段(稀疏成功帧≈0)

    std::array<Pose2D, 5> robots{};
    std::array<Vec2, 5>   pixels{};
    std::array<int, 5>    ids{};
    int numOur = 0;
    identifyRobots(det, masks, teamBlobs, robots, pixels, ids, numOur);
    associateWithHistory(teamBlobs, robots, ids, numOur);
    // ── 车号连续性门(2026-07-28 真机实锤: 4号与门将车号点混淆互换, 单帧瞬移110cm,
    //    交叉指令把真4号按门将逻辑开回家→驶入球门→门内丢失"断联") ──
    // 已确立身份的车单帧位移>25cm=物理不可能(130fps真车≤2cm/帧), 判"冒名"当帧拒收
    // (拒收=当帧不可见, 引擎冻结上帧位姿+发停车令, 好过发交叉指令)。同一新位置连续
    // 5帧坐实才改判接受(兼容裁判摆位/遮挡后远处重现); 断看≥8帧后重现视为重捕直接收。
    ++visSeq_;
    {
        int w = 0;
        for (int i = 0; i < numOur; ++i) {
            const int id = ids[i];
            bool accept = true;
            if (id >= 0 && id < 5) {
                const Vec2 p = robots[i].position();
                const bool recent = (visSeq_ - idLastSeen_[id]) <= 8;
                if (recent && p.distTo(idLastPos_[id]) > 25.0) {
                    if (idPendCnt_[id] > 0 && p.distTo(idPendPos_[id]) < 12.0) ++idPendCnt_[id];
                    else { idPendPos_[id] = p; idPendCnt_[id] = 1; }
                    if (idPendCnt_[id] >= 5) idPendCnt_[id] = 0;      // 5帧坐实→接受
                    else accept = false;
                } else {
                    idPendCnt_[id] = 0;
                }
                if (accept) {
                    // 朝向连续性(2026-07-28 车3贴墙实锤: 色标被画幅边缘裁掉→朝向错90°,
                    // 控制环以为朝东实际朝南怼墙6.5s)。位置连续的车单帧转角>25°物理
                    // 不可能(90fps真车≤8°/帧), 拒收当帧朝向沿用上帧。
                    // 重捕堵洞(2026-07-28 车2"靠边方向出问题"实锤: 贴边车闪断1-10帧,
                    // 每次重现直接收新鲜朝向=错朝向入口): 短断(≤12帧)且原地重现的车,
                    // 朝向仍过门——阈值按断看时长放宽(0.45+0.35/帧≈真车满速自旋余量),
                    // 真旋转不冤枉, 90°/180°翻转拦下。长断/远跳(裁判摆位)照旧直收。
                    // ★闩锁修复(2026-07-28 03:15 用户"一贴边方向就错"): 旧门只要
                    // 差>阈值就无条件沿用上帧——若错朝向先一步被收下(贴边首帧读歪),
                    // 之后回来的【正确】读数因差90°同样被拒→错朝向被永久闩死(车按
                    // 错朝向怼墙不止)。改为待确认制(照位置门成例): 连续读到一致的新
                    // 朝向 kThFix 帧即接受(真旋转/纠错都放行), 孤立跳变才拦。
                    const long long gap = visSeq_ - idLastSeen_[id];
                    if (gap <= 12 && p.distTo(idLastPos_[id]) < 15.0) {
                        const double thNew = robots[i].theta;
                        const double dTh = std::fabs(normalizeAnglePI(thNew - idLastTheta_[id]));
                        if (dTh > 0.45 + 0.35 * (double)(gap - 1)) {
                            constexpr int kThFix = 4;    // ≈45ms@90Hz: 拦孤立跳变, 不闩死持续读数
                            if (thPendCnt_[id] > 0 &&
                                std::fabs(normalizeAnglePI(thNew - thPendTh_[id])) < 0.35)
                                ++thPendCnt_[id];
                            else { thPendTh_[id] = thNew; thPendCnt_[id] = 1; }
                            if (thPendCnt_[id] < kThFix)
                                robots[i].theta = idLastTheta_[id];   // 未坐实: 沿用上帧
                            else
                                thPendCnt_[id] = 0;                   // 坐实: 接受新朝向
                        } else {
                            thPendCnt_[id] = 0;
                        }
                    }
                    idLastPos_[id] = p; idLastSeen_[id] = visSeq_;
                    idLastTheta_[id] = robots[i].theta;
                }
            }
            if (accept) {
                if (w != i) { robots[w] = robots[i]; pixels[w] = pixels[i]; ids[w] = ids[i]; }
                ++w;
            }
        }
        numOur = w;
    }
    // ── 成对互换回正(2026-07-28 用户令"取消后卫和门将的身份互换"): 相邻车(门将与
    // 后卫仅隔10-15cm)的车号互换躲得过25cm瞬移门——A的新位≈B的旧位且B的新位≈A的
    // 旧位、而各自对不上自己的旧位 → 判定"换号", 当帧把两车的 id 掰回来(位姿跟人走,
    // 编号跟历史走)。互换是交叉指令之源: 门将拿后卫指令冲出+后卫拿门将指令扎入=对撞。──
    for (int i = 0; i < numOur; ++i) {
        for (int j = i + 1; j < numOur; ++j) {
            const int a = ids[i], b = ids[j];
            if (a < 0 || a >= 5 || b < 0 || b >= 5) continue;
            // 2026-07-28 "丢一个后卫车号→3号被当门将往门里冲"实锤: 重捕换号超出
            // 10帧窗(闪断专用)。交叉指纹(两车新位互坐对方旧位且都对不上自己)在0.7s
            // 内不会被正常走位伪造→窗放宽到60帧, 覆盖"丢几十帧后重捕认反"场景。
            if ((visSeq_ - idLastSeen_[a]) > 60 || (visSeq_ - idLastSeen_[b]) > 60) continue;
            const Vec2 pa = robots[i].position(), pb = robots[j].position();
            const bool crossed = pa.distTo(idLastPos_[b]) < 7.0 && pb.distTo(idLastPos_[a]) < 7.0;
            const bool straight = pa.distTo(idLastPos_[a]) < 7.0 || pb.distTo(idLastPos_[b]) < 7.0;
            if (crossed && !straight) {
                std::swap(ids[i], ids[j]);
                idLastPos_[ids[i]] = robots[i].position(); idLastSeen_[ids[i]] = visSeq_;
                idLastPos_[ids[j]] = robots[j].position(); idLastSeen_[ids[j]] = visSeq_;
                idLastTheta_[ids[i]] = robots[i].theta;    idLastTheta_[ids[j]] = robots[j].theta;
                LOGW("VISION", "车号互换回正: %d号↔%d号(交叉位置指纹, 已掰回)", a + 1, b + 1);
            }
        }
    }
    lastNumOur_ = numOur;   // 稀疏路径回落判据: 下帧稀疏找到的队标块须≥此数
    auto t4 = tick();   // ← 我方读号+关联 段
    // 场外被剔除车 → 画面灰显清单(不进策略, 消灭"检不到还是被判场外"的观察盲区)
    result.numOurExcluded = exclN_;
    for (int i = 0; i < exclN_; ++i) {
        result.ourExcluded[i]      = exclW_[i];
        result.ourExcludedPixel[i] = exclP_[i];
        result.ourExcludedIDs[i]   = exclId_[i];
    }

    // 调试：记录所有队标块的中心 + 4 识别点（供界面核对色标几何）
    result.numTeamBlobs = std::min<int>(8, static_cast<int>(teamBlobs.size()));
    result.visionDenseScan = !sparseOk;
    for (int bi = 0; bi < result.numTeamBlobs; ++bi) {
        if(cfg_.post1442Fixes) {
        const auto& blob = teamBlobs[bi];
        double heading = 0;
        const int decoded = readRobotID(det, masks, blob, heading);
        const bool sideA = isBlackDot(det, masks, blob.refPoints[0]) && isBlackDot(det, masks, blob.refPoints[1]);
        const bool sideB = isBlackDot(det, masks, blob.refPoints[2]) && isBlackDot(det, masks, blob.refPoints[3]);
        result.teamDecode[bi] = decoded >= 0 ? decoded : (sideA == sideB ? -1 : -2);
        const auto& bb = blob.bbox;
        result.teamBoxPx[bi] = {{{double(bb.x), double(bb.y)}, {double(bb.x + bb.width), double(bb.y)},
                                {double(bb.x + bb.width), double(bb.y + bb.height)}, {double(bb.x), double(bb.y + bb.height)}}};
        for (int k = 0; k < 4; ++k)
            result.teamPointColor[bi][k] = judgeColor(det, masks, blob.refPoints[k]);
        }
        result.teamCenterPx[bi] = teamBlobs[bi].centroidPixel;
        for (int k = 0; k < 4; ++k)
            result.teamRefPx[bi][k] = { static_cast<double>(teamBlobs[bi].refPoints[k].x),
                                        static_cast<double>(teamBlobs[bi].refPoints[k].y) };
    }

    for (int i = 0; i < 5; ++i) {
        result.ourRobots[i]      = (i < numOur) ? robots[i] : prevRobots_[i];
        result.ourRobotsPixel[i] = (i < numOur) ? pixels[i] : Vec2{-1, -1};
        result.robotIDs[i]       = (i < numOur) ? ids[i]    : -1;
    }
    result.numOurRobots = numOur;

    // Stage 4a(2026-07-20): 对手编号+朝向解码(先于原始检出——解号结果作身份确认
    // 印记, 供下方原始检出过滤)。解码复用队标几何+readRobotID(对手同编码方式)。
    // 降频每 3 帧(2026-07-21 掉帧实锤): 连通域+读号是场景重载大头, 缓存帧间沿用。
    // 复活(2026-07-27 深夜): 曾按"舍弃对手识别"令禁用, 但真对手上场后检出闪烁——
    // 解号印记过滤是对手检测的稳定器(拒影子/反光幽灵块), 不只喂已弃的快/慢层。
    // 用户令"对手还是要识别的"→恢复。均摊开销≈1-2ms(每3帧一次, ROI+矩形核已提速)。
    if (oppFrameCounter_ % 3 == 0) {
        std::vector<BlobInfo> oppIdBlobs;
        if (sparseOk) oppIdBlobs = sparseOppGeom_;   // 稀疏帧: 泛洪几何blob直接复用
        else detectTeamBlobs(masks[static_cast<int>(ObjectType::OPP)], oppIdBlobs);
        identifyOpponents(det, masks, oppIdBlobs,
                          oppIdentCacheW_, oppIdentCacheP_,
                          oppIdentCacheId_, oppIdentCacheN_);
    }
    result.oppIdentWorld = oppIdentCacheW_;
    result.oppIdentPixel = oppIdentCacheP_;
    result.oppIdentIDs   = oppIdentCacheId_;
    result.numOppIdent   = oppIdentCacheN_;
    // 身份确认印记维护: 解号成功→印记跟随刷新; 3s(75帧)过期。
    // 合并半径 8cm(2026-07-21 真机实锤修复): 原 25cm 会把 15~21cm 间距的邻车
    // 印记吞并成一个——2号车解码 5/5 成功却在自己位置 18cm 内找不到印记, 被
    // "无编号确认"拒成隐形车。8cm 只覆盖同车帧间移动(25fps 下 ≤8cm), 且小于
    // 贴身两车的最小中心距(7.5cm 车宽)与确认半径 18cm——三个半径不再打架。
    // 合并只为控印记数量, 不合并顶多多留几条印记(75帧后过期), 无副作用。
    ++oppFrameCounter_;
    for (int i = 0; i < result.numOppIdent; ++i) {
        Vec2 cw{result.oppIdentWorld[i].x, result.oppIdentWorld[i].y};
        bool merged = false;
        for (auto& c : oppConfirms_) {
            if (std::hypot(c.w.x - cw.x, c.w.y - cw.y) < 8.0) {
                c.w = cw; c.frame = oppFrameCounter_; merged = true; break;
            }
        }
        if (!merged) oppConfirms_.push_back({cw, oppFrameCounter_});
    }
    oppConfirms_.erase(
        std::remove_if(oppConfirms_.begin(), oppConfirms_.end(),
                       [this](const OppConfirm& c) {
                           return oppFrameCounter_ - c.frame > 75;
                       }),
        oppConfirms_.end());

    // Stage 4: Opponents(oppBlobs 已由上方并行段算好)
    // 检出顺序=面积降序, 帧间会洗牌; 过跟踪器换成稳定槽位(下标跨帧同车),
    // 漏检(粘连长条被面积门滤掉等)槽位滑行保持 —— 下游速度帧差才可信。
    // ── 场界过滤(2026-07-20 实锤修复): 旧逻辑贪婪取面积前5、无合理性检查——
    // 场上只有4台对手时, 第5槽被"场地边缘的蓝色噪声块"顶替(墙外深色区漏过
    // 阈值), 跟踪器再把它滑行固化成幽灵对手。世界坐标落在墙外(含标定边缘
    // 误差余量6cm)=物理上不可能是车, 一律拒绝; 逐个过滤后仍最多取5。
    // 未标定(groundMap空, pixelToWorld返回像素原值)时跳过过滤, 不误伤。
    const bool canFilter = !cfg_.groundMap.empty();
    static int oppDiagFrame = 0;
    const bool oppDiag = (++oppDiagFrame % 15 == 1);
    int numDet = 0;
    std::array<Vec2, 5> oppDet{};
    for (size_t bi = 0; bi < oppBlobs.size() && numDet < 5; ++bi) {
        Vec2 w = pixelToWorldElevated(cv::Point2f(
            static_cast<float>(oppBlobs[bi].centroidPixel.x),
            static_cast<float>(oppBlobs[bi].centroidPixel.y)), 7.5);
        // ── 形状学判据(2026-07-20 二轮修复: 墙根阴影/边界带的世界坐标落在场内,
        // 位置过滤够不着)。真车标签=实心矩形: bbox长宽比≤2.4(45°斜放≈1),
        // 填充率≥0.4; 墙边噪声=细长条(高长宽比)或稀疏碎片(低填充)。
        // 阈值留粘连余量: 两车首尾相接≈长宽比4.7且实心, 只在低填充时才按高比拒。
        const int bw = oppBlobs[bi].bbox.width, bh = oppBlobs[bi].bbox.height;
        const double aspect = static_cast<double>(std::max(bw, bh)) /
                              std::max(1, std::min(bw, bh));
        const double fill = static_cast<double>(oppBlobs[bi].area) /
                            std::max(1, bw * bh);
        const char* verdict = nullptr;
        // 身份确认判据(用户洞察: 真车一定解得出号): 有任何解号印记在场时,
        // 检出须落在某印记18cm内; 整场零解号(陌生编码对手)则本判据自动失效
        bool idConfirmed = oppConfirms_.empty();
        for (const auto& c : oppConfirms_) {
            if (std::hypot(c.w.x - w.x, c.w.y - w.y) < 18.0) { idConfirmed = true; break; }
        }
        // 场外双判据(2026-07-21 契约修订): ①裙边真实距离(新烘焙表, ±30cm 裙边
        // 保留场外真距)——超场界 6cm 判墙外, 球门带放宽 20cm 容冲门;
        // ②钳制签名(存量旧表兼容, 新表不会触发)。
        const bool inGoalBand_ = w.y > 65.0 && w.y < 115.0;
        const double xLo_ = inGoalBand_ ? -20.0 : -6.0;
        const double xHi_ = inGoalBand_ ? 240.0 : 226.0;
        const bool eX_ = w.x < 0.2 || w.x > 219.8;
        const bool eY_ = w.y < 0.2 || w.y > 179.8;
        const bool goalMouth_ = eX_ && !eY_ && inGoalBand_;
        if (canFilter && (w.x < xLo_ || w.x > xHi_ || w.y < -6.0 || w.y > 186.0))
            verdict = "拒:墙外(裙边)";
        else if (canFilter && (eX_ || eY_) && !goalMouth_)
            verdict = "拒:场外(钳制签名)";
        else if (fill < 0.30)                  verdict = "拒:填充低(碎片/斜条)";
        else if (aspect > 5.0)                 verdict = "拒:过细长(边界带)";
        else if (aspect > 3.2 && fill < 0.45)  verdict = "拒:细长且不实心";
        else if (!idConfirmed)                 verdict = "拒:附近无编号确认(疑固定蓝物)";
        if (oppDiag)
            dlog("  对手候选: 世界(%.0f,%.0f) area=%d bbox=%dx%d 长宽比=%.1f 填充=%.2f → %s\n",
                 w.x, w.y, (int)oppBlobs[bi].area, bw, bh, aspect, fill,
                 verdict ? verdict : "采纳");
        if (verdict) continue;
        // 通过裁决 → 钳回场内(策略/跟踪器消费域与旧契约逐位一致)
        w.x = std::clamp(w.x, 0.0, 220.0);
        w.y = std::clamp(w.y, 0.0, 180.0);
        oppDet[numDet] = w;
        result.opponentsPixel[numDet]    = oppBlobs[bi].centroidPixel;   // 画面标注用
        result.opponentsRawWorld[numDet] = w;
        ++numDet;
    }
    result.numOpponentsRaw = numDet;
    // 检出关联车号(2026-07-24 真机实锤 对手解号4-5/5台): 每个原始检出找最近的
    // 已解号对手(Stage4a缓存, ≤kGate), 命中则贴真车号 → OppTracker 按号锚定槽位
    // (贴身交叉/面积抖动不串道, 比纯位置最近邻可靠); 未命中走位置最近邻兜底。
    // 缓存是每3帧解一次的号——3帧位置偏差 <kGate(30cm) 门内可关联。解号=0(如
    // 真机对手无号/frame_diff)时全 -1 → 纯最近邻, 逐位=原行为。
    std::array<int, 5> detId; detId.fill(-1);
    for (int i = 0; i < numDet; ++i) {
        double best = vision::OppTracker::kGate; int bj = -1;
        for (int j = 0; j < oppIdentCacheN_; ++j) {
            double dist = std::hypot(oppDet[i].x - oppIdentCacheW_[j].x,
                                     oppDet[i].y - oppIdentCacheW_[j].y);
            if (dist < best) { best = dist; bj = j; }
        }
        if (bj >= 0) detId[i] = oppIdentCacheId_[bj];
    }
    oppTracker_.update(oppDet, detId, numDet);
    result.numOpponents = oppTracker_.count();
    for (int i = 0; i < result.numOpponents; ++i)
        result.opponents[i] = oppTracker_.positions()[i];
    // 编号锚定诊断(2026-07-24, 非静默每15帧): 打各槽车号+位置, 直接看编号有没有
    // 接上跟踪器(号≥0=按号锚定, -1=纯位置最近邻)。比赛静默时自动停(dlog 内控)。
    if (oppFrameCounter_ % 15 == 0 && result.numOpponents > 0) {
        char sb[256]; int so = 0;
        for (int i = 0; i < result.numOpponents && so < 210; ++i)
            so += std::snprintf(sb + so, sizeof(sb) - so, "%s槽%d=号%d(%.0f,%.0f)",
                                i ? " " : "", i, oppTracker_.slotId(i),
                                result.opponents[i].x, result.opponents[i].y);
        dlog("对手跟踪(编号锚定): %s\n", sb);
    }

    // (对手编号解码已前移至 Stage 4a——解号印记要先于原始检出过滤生效)

    // Stage 4b: Ball(ballBlobs 已由上方并行段算好)
    // 球候选防吸车(2026-07-23 真机实锤: 场上无球时 3号车色标被当成球)。
    // 球物理上不可能在车顶——候选中心落在任何已检出车辆中心 18px(≈3.5cm)内
    // 一律跳过(贴车带球时球心与车心 ≥6cm≈29px, 不误伤), 取第一个干净候选。
    int ballPick = -1;
    for (size_t bi = 0; bi < ballBlobs.size(); ++bi) {
        const double bx = ballBlobs[bi].centroidPixel.x;
        const double by = ballBlobs[bi].centroidPixel.y;
        auto nearPx = [&](double px, double py) {
            return std::hypot(px - bx, py - by) < 18.0;
        };
        bool onRobot = false;
        for (int i = 0; i < numOur && !onRobot; ++i)
            onRobot = nearPx(pixels[i].x, pixels[i].y);
        for (int i = 0; i < result.numOpponentsRaw && !onRobot; ++i)
            onRobot = nearPx(result.opponentsPixel[i].x, result.opponentsPixel[i].y);
        for (int i = 0; i < oppIdentCacheN_ && !onRobot; ++i)
            onRobot = nearPx(oppIdentCacheP_[i].x, oppIdentCacheP_[i].y);
        if (!onRobot) { ballPick = static_cast<int>(bi); break; }
    }
    result.ballVisible = ballPick >= 0;
    if (result.ballVisible)
        result.ballPixel = { ballBlobs[ballPick].centroidPixel.x,
                             ballBlobs[ballPick].centroidPixel.y };
    if (result.ballVisible) {
        Vec2 bw = pixelToWorldElevated(cv::Point2f(
            static_cast<float>(ballBlobs[ballPick].centroidPixel.x),
            static_cast<float>(ballBlobs[ballPick].centroidPixel.y)), 4.3);
        // 裙边表下钳回场内(球滚进门洞读负值, 策略消费域保持旧契约)
        bw.x = std::clamp(bw.x, 0.0, 220.0);
        bw.y = std::clamp(bw.y, 0.0, 180.0);
        result.ball = bw;
    } else {
        result.ball = prevBall_;
    }

    // Stage 7: Occlusion recovery
    guessBallFromRobots(result.ourRobots, result.numOurRobots,
                        result.opponents, result.numOpponents,
                        result.ball, result.ballVisible);

    // Stage 8: Kalman
    updateKalman(result.ourRobots, result.opponents, result.ball);

    // Persist for next frame
    for (int i = 0; i < 5; ++i) {
        prevRobots_[i]   = result.ourRobots[i];
        prevOpponents_[i] = result.opponents[i];
    }
    prevBall_ = result.ball;
    prevBallValid_ = result.ballVisible;

    result.timestamp = static_cast<double>(cv::getTickCount()) /
                       cv::getTickFrequency();
    if (kVisPerf) {
        // 分段累计: denoise/掩码/TEAM连通域/我方读号/对手+球+其余
        auto t5 = tick();
        static double aDn=0, aMk=0, aTm=0, aId=0, aRest=0; static int vn=0;
        aDn += msBetween(t0, t1); aMk += msBetween(t1, t2); aTm += msBetween(t2, t3);
        aId += msBetween(t3, t4); aRest += msBetween(t4, t5);
        if (++vn >= 100) {
            LOGI("VISPERF", "视觉分段均值: 降噪%.1f 稀疏%.1f 密集回落%.1f 读号%.1f 其余(对手+球)%.1f ms",
                 aDn/vn, aMk/vn, aTm/vn, aId/vn, aRest/vn);
            aDn=aMk=aTm=aId=aRest=0; vn=0;
        }
    }
    return result;

    } catch (const cv::Exception& e) {
        // 视觉管线中任何 OpenCV 异常都不会导致程序崩溃，
        // 返回空结果，下一帧继续尝试。
        // e.what() 可输出到 stderr 方便排查具体出错位置。
        LOGE("VISION", "cv::Exception: %s", e.what());
        return VisionResult{};
    } catch (const std::exception& e) {
        LOGE("VISION", "std::exception: %s", e.what());
        return VisionResult{};
    }
}

} // namespace fira
