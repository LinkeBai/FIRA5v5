/// @file MainWindow.cpp
/// @brief Qt6 主窗口实现 — 还原原版 MFC 界面布局
/// @date 2026-07-06
///
/// 原版 MFC 对话框 (CFIRADlg, 705x400) 布局：
///   ┌──────────────────────┬────────────────────┐
///   │ 视频画面 (408x255)    │ 属性页 (标定/颜色/  │
///   │                      │  比赛/决策)         │
///   ├──────────────────────┤                    │
///   │ RGB→H | Save | Load  │  (276x388)         │
///   ├────┬────┬────┬────┬──┤                    │
///   │设备│触发│参数│白平│图像│                    │
///   │控制│控制│设置│衡  │处理│                    │
///   └────┴────┴────┴────┴──┴────────────────────┘

#include "MainWindow.hpp"
#include "core/Log.hpp"
#include "strategy/Tunables.hpp"
#include "ui/CameraCalibWidget.hpp"
#include "ui/ColorTunerWidget.hpp"
#include "ui/GameControlWidget.hpp"
#include "ui/Std13Widget.hpp"
#include "ui/TuningTrialsWidget.hpp"
#include "ui/FieldViewWidget.hpp"
#include "ui/DiagnosticsPanel.hpp"
#include "ui/AIPanelWidget.hpp"
#include "vision/Calibration.hpp"
#include <opencv2/imgproc.hpp>   // findContours(标定场界叠加提取)
#if __has_include(<opencv2/3d.hpp>)
#include <opencv2/3d.hpp>        // findHomography(OpenCV 5)
#else
#include <opencv2/calib3d.hpp>   // findHomography(OpenCV 4)
#endif
#ifdef FIRA_HAS_DAHENG
#include "hal/win/DahengCamera.hpp"   // 曝光/增益设置需要具体相机类型
#endif

#include <QSplitter>
#include <QSettings>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QDir>
#include <QDateTime>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QStatusBar>
#include <QElapsedTimer>
#include <QApplication>
#include <QMessageBox>
#include <QProcess>
#include <QRegularExpression>
#include <QResizeEvent>
#include <QTabBar>
#include <algorithm>
#include <QColor>
#include <QCoreApplication>
#include <QNetworkAccessManager>
#include <QNetworkRequest>
#include <QNetworkReply>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>   // groundmap.bin 存在性探测（手动标定覆盖语义）

namespace fira::ui {

namespace {
// 部署策略参数(2026-09-22 用户令"只保留这个版本": 删除策略选择/战术包开关与
// champion_params.ini 加载, 参数直接写死)。其余 Tunables 保持默认(=原版)。
// 取舍依据见仿真消融记录: 射门数值参数/接近选点/门前收尾/临门补射/定位球/稳定包
// 保留; 名额帽/禁区守卫/开球回半场/弧形双卫/通道规划/快速捕球/贴球锁定已删代码。
fira::strategy::Tunables deployTunables() {
    fira::strategy::Tunables t{};
    t.fixShoot        = 1.0;
    t.fixFinish       = 1.0;
    t.fixSetpiece     = 1.0;
    t.fixStable       = 1.0;
    t.fixApproachPick = 1.0;
    t.windupFrames    = 24;
    t.endVXishu       = 1.15;
    t.assistShootDist     = 30.0;
    t.assistShootDistNear = 26.0;
    t.assistLagX      = 28.0;
    t.assistLagY      = 26.0;
    t.nepMaxD         = 12.0;
    t.nepMaxE         = 3.5;
    return t;
}
} // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    // 标题带编译时间戳：一眼确认运行的是不是刚编译的版本。
    // （若标题时间比你上次编译早，说明 VS 用旧 exe 跑了——关掉正在运行的
    //  实例、重新生成后再运行。）
    setWindowTitle(QStringLiteral("FIRA 5V5 机器人足球 · 旧流程偏移射门版  [构建 %1 %2]")
                       .arg(QString::fromLatin1(__DATE__))
                       .arg(QString::fromLatin1(__TIME__)));
    resize(1080, 640);  // 原版 705x400 对话框单位 ≈ 1060x600 像素
    setupUI();
    fira::strategy::setTunables(deployTunables());   // 启动即生效(归位等开赛前路径也用同一版本)
}

MainWindow::~MainWindow() {
    closeVisionAudit();
    if (grabTimer_) grabTimer_->stop();
    // 先停发送线程(join后transmitter_独占归UI), 再补一发急停
    sendRun_ = false;
    if (sendThread_.joinable()) sendThread_.join();
    if (transmitter_) transmitter_->stop();
}

// ── 发送线程(2026-07-27): 所有轮速指令的唯一出口。send()的HID阻塞(~20ms)全部
// 发生在此线程, 视觉/策略环零阻塞; sendPending_覆盖式投递=中间帧合并, 车恒拿最新。──
void MainWindow::senderLoop() {
    while (sendRun_) {
        WheelVelocity c5[5];
        bool doSend = false;
        int stops = 0;
        {
            std::lock_guard<std::mutex> lk(sendMx_);
            if (stopBursts_ > 0) { stops = stopBursts_; stopBursts_ = 0; }
            else if (sendPending_) {
                for (int i = 0; i < 5; ++i) c5[i] = sendBuf_[i];
                sendPending_ = false;
                doSend = true;
            }
        }
        if (stops > 0) {
            for (int i = 0; i < stops && transmitter_; ++i) transmitter_->stop();
        } else if (doSend) {
            if (transmitter_ && transmitter_->isConnected()) {
                const auto t0 = std::chrono::steady_clock::now();
                transmitter_->send(c5);
                const double ms = std::chrono::duration<double, std::milli>(
                                      std::chrono::steady_clock::now() - t0).count();
                perfSendMs_ = 0.9 * perfSendMs_ + 0.1 * ms;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

void MainWindow::postSend(const WheelVelocity c5[5]) {
    if (!sendRun_) return;                      // 线程未起(发射器没init成)=静默丢弃
    std::lock_guard<std::mutex> lk(sendMx_);
    for (int i = 0; i < 5; ++i) sendBuf_[i] = c5[i];
    sendPending_ = true;
}

void MainWindow::postStop(int bursts) {
    if (!sendRun_) { if (transmitter_) transmitter_->stop(); return; }   // 兜底直发
    std::lock_guard<std::mutex> lk(sendMx_);
    stopBursts_ = std::max(stopBursts_, bursts);
    sendPending_ = false;                       // 急停优先, 丢弃未发的普通指令
}

// exe 目录绝对路径(2026-07-20): groundmap.bin 此前按裸相对路径解析, 从 VS
// 调试器启动(cwd=build/根)会静默读不到。MSVC 的 std 文件 API 吃 ANSI 编码,
// 本仓库路径含中文 → 必须 toLocal8Bit, 不能 toStdString(UTF-8)。
static QString exeFilePath(const char* name) {
    return QCoreApplication::applicationDirPath() + QLatin1Char('/') + QLatin1String(name);
}
static std::string exeFilePathStd(const char* name) {
    return std::string(exeFilePath(name).toLocal8Bit().constData());
}

// ── UI 随窗口等比缩放(2026-07-20 用户实锤: 窗口放大只拉宽不放大, 按钮全被
// 拉扁失去比例) ── 因子取宽高短板(1280×800 设计基线), 字体驱动布局类控件
// 自然长大; 写死像素的控件(标定十字键/采色放大镜/HSI色轮等)由各页 setUiScale
// 从设计基线等比重设(幂等)。
void MainWindow::applyUiScale() {
    const double f = std::clamp(std::min(width() / 1280.0, height() / 800.0), 1.0, 1.8);
    if (std::abs(f - lastUiScale_) < 0.04) return;   // 抖动阈值, 避免连续重排
    lastUiScale_ = f;
    QFont base = QApplication::font();
    base.setPointSizeF(base.pointSizeF() > 0 ? base.pointSizeF() * f : 9.0 * f);
    setFont(base);   // 未显式设字体的子控件全部继承
    if (calibWidget_) calibWidget_->setUiScale(f);
    if (colorTuner_)  colorTuner_->setUiScale(f);
}

void MainWindow::resizeEvent(QResizeEvent* e) {
    QMainWindow::resizeEvent(e);
    applyUiScale();
}

// ── 逐车轮速微调(2026-07-21): 单车电机/静摩擦不对称(如 3号起步右拐)的
// 软件配平。exe 目录 wheel_trim.ini, 每行 trimL<车号>=系数 / trimR<车号>=系数,
// 车号 1-5, 系数建议 0.85~1.15; 缺文件/缺键=1.0(不干预)。
// 右拐=左轮偏强 → 调小该车 trimL(如 trimL3=0.93); 左拐反之调 trimR。──
// ── 标定失配自检(2026-07-24, 用户实锤: 相机被转了7°, 蓝框叠加是旧标定的死
// 像素线、旋转支点在画面中央——肉眼完全看不出失配, 拿过期坐标打了半场)。
// 标定时存下"白线应在的像素"签名点, 运行时每100帧对照: 点上灰度须比
// ±10px 邻域背景亮15+(白线~100 vs 黑垫~30, 余量大; 相对判定不怕曝光整体
// 增减)。命中率<45% 连续3次 → 红字报警+日志, 只提醒不拦停。──
void MainWindow::loadCalibSignature() {
    calibSig_.clear();
    sigLowStreak_ = 0;
    sigAlarmed_ = false;
    std::ifstream f(exeFilePathStd("calib_signature.txt"));
    double x = 0, y = 0;
    while (f >> x >> y)
        calibSig_.emplace_back(static_cast<float>(x), static_cast<float>(y));
    if (!calibSig_.empty())
        LOGI("VISION", "标定签名已加载: %d 点(失配自检开启, 每100帧对照)",
             static_cast<int>(calibSig_.size()));
    visionEngine_.setAlignSignature(calibSig_);   // 自动回正共用同一份签名
    // 持久化修正恢复(2026-07-24 用户问"回正了为啥不写进去"): 回正提交时落盘
    // align_correction.ini, 开机在此恢复——修正永远相对【原始标定基准】, 反复
    // 回正是刷新同一修正而非叠加, 不累积误差; groundmap 金标准表保持纯净。
    {
        std::ifstream af(exeFilePathStd("align_correction.ini"));
        double M[2][3], dx = 0, dy = 0, dg = 0;
        if (af >> M[0][0] >> M[0][1] >> M[0][2] >> M[1][0] >> M[1][1] >> M[1][2]
               >> dx >> dy >> dg) {
            visionEngine_.setAlignCorrection(M, dx, dy, dg);
            lastAlignDx_ = lastAlignDy_ = lastAlignDeg_ = 1e9;   // 强制蓝框首帧重投
            if (std::fabs(dx) + std::fabs(dy) + std::fabs(dg) > 0.5) {
                calibLabel_->setText(QStringLiteral("标定: 自动回正(Δx%1 Δy%2 %3°)")
                                         .arg(int(dx)).arg(int(dy)).arg(dg, 0, 'f', 1));
                calibLabel_->setStyleSheet(QStringLiteral("color:#c80; font-weight:bold"));
            }
        }
    }
}

void MainWindow::checkCalibSignature(const cv::Mat& bgr) {
    if (calibSig_.empty() || bgr.empty() || bgr.type() != CV_8UC3) return;
    if ((++sigCheckCtr_ % 100) != 0) return;
    auto grayAt = [&](int x, int y) -> int {
        if (x < 0 || y < 0 || x >= bgr.cols || y >= bgr.rows) return -1;
        const cv::Vec3b& v = bgr.at<cv::Vec3b>(y, x);
        return (static_cast<int>(v[0]) + v[1] + v[2]) / 3;
    };
    // 自动回正生效时, 对照点按当前位姿 T 折算(白线已随相机移动)
    double M[2][3];
    const bool hasAlign = visionEngine_.alignForward(M);
    int hit = 0, tot = 0;
    static const int off[4][2] = {{10, 0}, {-10, 0}, {0, 10}, {0, -10}};
    for (const auto& q : calibSig_) {
        double qx = q.x, qy = q.y;
        if (hasAlign) {
            const double px = qx, py = qy;
            qx = M[0][0] * px + M[0][1] * py + M[0][2];
            qy = M[1][0] * px + M[1][1] * py + M[1][2];
        }
        const int x = static_cast<int>(qx + 0.5), y = static_cast<int>(qy + 0.5);
        const int g = grayAt(x, y);
        if (g < 0) continue;
        int bg = 255;
        for (const auto& o : off) {
            const int b = grayAt(x + o[0], y + o[1]);
            if (b >= 0) bg = std::min(bg, b);
        }
        ++tot;
        if (g >= bg + 15) ++hit;
    }
    if (tot < 50) return;
    const double ratio = static_cast<double>(hit) / tot;
    // 命中率下滑 → 先尝试自动回正(在线求解位姿偏移, 世界坐标即刻折算),
    // 回正成功则下轮按新位姿复测; 偏移超包络(被撞太狠)→ 直接报警请求重标。
    if (ratio < 0.75) {
        const int r = visionEngine_.estimateAutoAlign(bgr);
        if (r == 1) {
            double dx, dy, dg;
            visionEngine_.alignParams(dx, dy, dg);
            if (std::fabs(dx) + std::fabs(dy) + std::fabs(dg) > 0.5) {
                calibLabel_->setText(QStringLiteral("标定: 自动回正(Δx%1 Δy%2 %3°)")
                                         .arg(int(dx)).arg(int(dy)).arg(dg, 0, 'f', 1));
                calibLabel_->setStyleSheet(QStringLiteral("color:#c80; font-weight:bold"));
            }
            // 持久化(用户令"回正了写进去"): 修正一提交即落盘, 重启自动恢复;
            // 复核判定"其实没偏"(恒等)时清档, 避免陈旧修正开机误加载。
            double M[2][3];
            if (visionEngine_.alignForward(M)) {
                std::ofstream af(exeFilePathStd("align_correction.ini"), std::ios::trunc);
                af << M[0][0] << " " << M[0][1] << " " << M[0][2] << " "
                   << M[1][0] << " " << M[1][1] << " " << M[1][2] << " "
                   << dx << " " << dy << " " << dg << "\n";
            } else {
                QFile::remove(exeFilePath("align_correction.ini"));
            }
        } else if (r == -1 && !sigAlarmed_) {
            sigAlarmed_ = true;
            LOGW("VISION", "自动回正超包络(相机被大幅移动), 世界坐标不可信, 请重新一键标定");
            calibLabel_->setText(QStringLiteral("标定: ⚠严重失配, 请重标"));
            calibLabel_->setStyleSheet(QStringLiteral("color:#d33; font-weight:bold"));
            statusBar()->showMessage(
                QStringLiteral("⚠ 相机被大幅移动, 自动回正无能为力: 请重新一键标定"), 20000);
            return;
        }
    }
    if (ratio < 0.45) {
        if (++sigLowStreak_ >= 3 && !sigAlarmed_) {
            sigAlarmed_ = true;
            LOGW("VISION", "标定失配报警: 白线签名命中率%.0f%%(阈45%%)——相机可能被"
                 "移动/旋转过, 当前世界坐标不可信, 请重新一键标定", ratio * 100);
            calibLabel_->setText(QStringLiteral("标定: ⚠疑似过期(命中%1%)")
                                     .arg(static_cast<int>(ratio * 100)));
            calibLabel_->setStyleSheet(QStringLiteral("color:#d33; font-weight:bold"));
            statusBar()->showMessage(
                QStringLiteral("⚠ 标定疑似过期: 相机可能动过, 请重新一键标定"), 15000);
        }
    } else {
        sigLowStreak_ = 0;
        if (sigAlarmed_ && ratio > 0.60) {
            sigAlarmed_ = false;
            calibLabel_->setStyleSheet(QString());
        }
    }
    // 蓝框随位姿走: 回正参数一变即重投(实现见 updateBoundaryOverlay)。
    {
        double dx, dy, dg;
        visionEngine_.alignParams(dx, dy, dg);
        if (std::fabs(dx - lastAlignDx_) > 0.5 || std::fabs(dy - lastAlignDy_) > 0.5 ||
            std::fabs(dg - lastAlignDeg_) > 0.05)
            updateBoundaryOverlay();
    }
}

// 蓝框按当前回正修正重投(2026-07-24 实锤返修: v1 只挂在每100帧检查里, 且启动
// 恢复发生在蓝框原稿生成之前——开程序头几秒(相机未开则永远)画的都是旧线。
// 现在恢复后/新标定后/参数变化时都立即调用, 蓝框任何时刻标注"白线实际在哪")。
void MainWindow::updateBoundaryOverlay() {
    if (fieldBoundaryRaw_.isEmpty()) return;
    double M[2][3];
    if (visionEngine_.alignForward(M)) {
        QVector<QPointF> poly;
        poly.reserve(fieldBoundaryRaw_.size());
        for (const QPointF& p : fieldBoundaryRaw_)
            poly.append({M[0][0] * p.x() + M[0][1] * p.y() + M[0][2],
                         M[1][0] * p.x() + M[1][1] * p.y() + M[1][2]});
        fieldView_->setFieldBoundary(poly);
        QVector<QPolygonF> boxes;
        for (const QPolygonF& b : boxPolysRaw_) {
            QPolygonF q;
            for (const QPointF& p : b)
                q << QPointF(M[0][0] * p.x() + M[0][1] * p.y() + M[0][2],
                             M[1][0] * p.x() + M[1][1] * p.y() + M[1][2]);
            boxes << q;
        }
        fieldView_->setBoxPolys(boxes);
    } else {
        fieldView_->setFieldBoundary(fieldBoundaryRaw_);   // 恒等/撤销=原稿
        fieldView_->setBoxPolys(boxPolysRaw_);
    }
    visionEngine_.alignParams(lastAlignDx_, lastAlignDy_, lastAlignDeg_);
}

void MainWindow::loadWheelTrim() {
    QFile f(exeFilePath("wheel_trim.ini"));
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return;
    int nSet = 0;
    while (!f.atEnd()) {
        const QString line = QString::fromUtf8(f.readLine()).trimmed();
        if (line.isEmpty() || line.startsWith('#')) continue;
        const QString k = line.section('=', 0, 0).trimmed();
        bool okV = false;
        const double v = line.section('=', 1).trimmed().toDouble(&okV);
        if (!okV || v < 0.5 || v > 1.5) continue;   // 越界值视为笔误, 拒绝
        if (k.startsWith("trimL") || k.startsWith("trimR")) {
            const int car = k.mid(5).toInt();
            if (car >= 1 && car <= 5) {
                (k[4] == QLatin1Char('L') ? trimL_ : trimR_)[car - 1] = v;
                ++nSet;
            }
        }
    }
    if (nSet > 0) {
        LOGI("HAL", "轮速微调已加载(wheel_trim.ini, %d 项): "
             "L[%.2f %.2f %.2f %.2f %.2f] R[%.2f %.2f %.2f %.2f %.2f]", nSet,
             trimL_[0], trimL_[1], trimL_[2], trimL_[3], trimL_[4],
             trimR_[0], trimR_[1], trimR_[2], trimR_[3], trimR_[4]);
    }
}

void MainWindow::applyWheelTrim(WheelVelocity c5[5]) const {
    for (int i = 0; i < 5; ++i) {
        c5[i].left  *= trimL_[i];
        c5[i].right *= trimR_[i];
    }
}

// 标定场界提取(2026-07-23): 从标定表算"世界坐标在场内"的像素区域外轮廓,
// 叠加到实时画面(青色虚线)。旧钳制表(全图皆场内)会画出贴图像边缘的框——
// 本身就是"该重标裙边表"的可见信号。
// 禁区轮廓反解(2026-09-22): 世界cm→像素。groundMap 只有 像素→世界 方向, 这里对
// 轮廓上每个点先用全场采样单应给初值, 再在 groundMap 上做 4 步牛顿(局部雅可比)
// 精化到亚像素——与识别链同一张表, 含畸变, 不依赖当帧目标。
static QPointF worldToPixelByMap(const cv::Mat& map, const cv::Mat& Hw2p, double wx, double wy) {
    std::vector<cv::Point2f> in{cv::Point2f((float)wx, (float)wy)}, out;
    cv::perspectiveTransform(in, out, Hw2p);
    double u = out[0].x, v = out[0].y;
    auto at = [&](double uu, double vv) {
        int x = std::clamp((int)std::lround(uu), 2, map.cols - 3);
        int y = std::clamp((int)std::lround(vv), 2, map.rows - 3);
        return map.at<cv::Vec2f>(y, x);
    };
    for (int it = 0; it < 4; ++it) {
        const cv::Vec2f g = at(u, v), gu = at(u + 2, v), gd = at(u - 2, v), gv = at(u, v + 2), gw = at(u, v - 2);
        const double a = (gu[0] - gd[0]) / 4.0, b = (gv[0] - gw[0]) / 4.0;   // ∂X/∂u ∂X/∂v
        const double c = (gu[1] - gd[1]) / 4.0, d = (gv[1] - gw[1]) / 4.0;   // ∂Y/∂u ∂Y/∂v
        const double det = a * d - b * c;
        if (std::abs(det) < 1e-9) break;
        const double ex = wx - g[0], ey = wy - g[1];
        u += ( d * ex - b * ey) / det;
        v += (-c * ex + a * ey) / det;
    }
    return {u, v};
}

static std::function<QPointF(Vec2)> shotProjectionFromMap(const cv::Mat& map,VisionEngine* vision) {
    if(map.empty())return {};
    std::vector<cv::Point2f> world,pixels;
    for(int y=0;y<map.rows;y+=20)for(int x=0;x<map.cols;x+=20){
        const auto g=map.at<cv::Vec2f>(y,x);
        if(g[0]>1 && g[0]<219 && g[1]>1 && g[1]<179){world.emplace_back(g[0],g[1]);pixels.emplace_back(float(x),float(y));}
    }
    if(world.size()<8)return {};
    const cv::Mat homography=cv::findHomography(world,pixels);
    if(homography.empty())return {};
    return [map,homography,vision](Vec2 v){
        QPointF q=worldToPixelByMap(map,homography,v.x,v.y);
        double matrix[2][3];
        if(vision->alignForward(matrix))q={matrix[0][0]*q.x()+matrix[0][1]*q.y()+matrix[0][2],matrix[1][0]*q.x()+matrix[1][1]*q.y()+matrix[1][2]};
        return q;
    };
}

static QVector<QPolygonF> boxPolysFromMap(const cv::Mat& map) {
    QVector<QPolygonF> out;
    if (map.empty()) return out;
    std::vector<cv::Point2f> w, px;
    for (int y = 0; y < map.rows; y += 20)
        for (int x = 0; x < map.cols; x += 20) {
            const cv::Vec2f g = map.at<cv::Vec2f>(y, x);
            if (g[0] >= 0 && g[0] <= 220 && g[1] >= 0 && g[1] <= 180) {
                w.emplace_back(g[0], g[1]);
                px.emplace_back((float)x, (float)y);
            }
        }
    if (w.size() < 8) return out;
    const cv::Mat H = cv::findHomography(w, px);
    if (H.empty()) return out;
    // 左大禁区 x∈[0,35] y∈[50,130], 门区 x∈[0,15] y∈[65,115]; 门线那条边不画(与场界重合)
    const double boxes[2][3] = {{35, 50, 130}, {15, 65, 115}};
    for (const auto& bx : boxes) {
        QPolygonF poly;
        auto edge = [&](double x0, double y0, double x1, double y1) {
            for (int i = 0; i <= 20; ++i) {
                const double t = i / 20.0;
                poly << worldToPixelByMap(map, H, x0 + (x1 - x0) * t, y0 + (y1 - y0) * t);
            }
        };
        edge(0, bx[1], bx[0], bx[1]);
        edge(bx[0], bx[1], bx[0], bx[2]);
        edge(bx[0], bx[2], 0, bx[2]);
        out << poly;
    }
    return out;
}

static QVector<QPointF> fieldBoundaryFromMap(const cv::Mat& map) {
    QVector<QPointF> poly;
    if (map.empty()) return poly;
    cv::Mat inField(map.rows, map.cols, CV_8UC1);
    for (int y = 0; y < map.rows; ++y) {
        const cv::Vec2f* row = map.ptr<cv::Vec2f>(y);
        uchar* m = inField.ptr<uchar>(y);
        for (int x = 0; x < map.cols; ++x)
            m[x] = (row[x][0] >= 0.f && row[x][0] <= 220.f &&
                    row[x][1] >= 0.f && row[x][1] <= 180.f) ? 255 : 0;
    }
    std::vector<std::vector<cv::Point>> ct;
    cv::findContours(inField, ct, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (ct.empty()) return poly;
    const auto& big = *std::max_element(ct.begin(), ct.end(),
        [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
            return cv::contourArea(a) < cv::contourArea(b);
        });
    for (const auto& pt : big) poly.append(QPointF(pt.x, pt.y));
    return poly;
}

// 一键标定脚本定位(2026-07-20 便携分发): 仓库布局(exe/../../tools)优先,
// 找不到再试 exe 目录内 tools/ —— 把 tools/auto_calib 拷进 Release 文件夹
// 即成完整分发包, 不必带整个仓库。
static QString autoCalibScriptPath() {
    const QString exeDir = QCoreApplication::applicationDirPath();
    for (const QString& cand : {QDir::cleanPath(exeDir + "/../../tools/auto_calib/auto_calib.py"),
                                exeDir + "/tools/auto_calib/auto_calib.py"})
        if (QFile::exists(cand)) return cand;
    return QString();
}

// 标定产物目录: 仓库布局用根下 calib_data(与现有工作流一致), 便携包用 exe/calib_data。
static QString calibDataDir() {
    const QString exeDir = QCoreApplication::applicationDirPath();
    const QString repoDir = QDir::cleanPath(exeDir + "/../../calib_data");
    const QString dir = QDir(repoDir).exists() ? repoDir : exeDir + "/calib_data";
    QDir().mkpath(dir);
    return dir;
}

void MainWindow::initialize(std::unique_ptr<hal::ICamera> cam,
                             std::unique_ptr<hal::ITransmitter> tx) {
    camera_ = std::move(cam);
    transmitter_ = std::move(tx);

    // 待机球场由 FieldViewWidget 矢量现画(2026-07-20 三版, 弃 ground.bmp:
    // 位图缩放在清晰度/铺满/完整三者上难两全), 无需加载任何图片。

    loadWheelTrim();   // 逐车轮速微调(wheel_trim.ini, 可选)

    VisionEngine::Config vcfg;
    // 视差修正(parallax.ini, 可选): cam_height_cm=相机镜头离地高度。
    // 车顶 7.5cm 在画面边缘被推出 3-5cm(H=2m 时), 表现为后卫线物理前提/
    // 边缘读数偏小/射门瞄偏——量一次相机高度即可全场系统性纠正。
    {
        QFile pf(exeFilePath("parallax.ini"));
        if (pf.open(QIODevice::ReadOnly | QIODevice::Text)) {
            while (!pf.atEnd()) {
                const QString line = QString::fromUtf8(pf.readLine()).trimmed();
                if (line.startsWith("cam_height_cm")) {
                    bool ok = false;
                    const double h = line.section('=', 1).trimmed().toDouble(&ok);
                    if (ok && h >= 60.0 && h <= 1000.0) {
                        vcfg.parallaxCamH = h;
                        LOGI("VISION", "视差修正已启用: 相机高度 %.0fcm "
                             "(车顶边缘位移约 ±%.1fcm 将被纠正)", h, 110.0 * 7.5 / h);
                    } else {
                        LOGW("VISION", "parallax.ini cam_height_cm 值非法(需 60~1000), 未启用");
                    }
                }
            }
        }
    }
    // ── 标定加载优先级: 自动标定bin → 手动标定yml → 无标定 ──
    // groundmap.bin 由自动标定工装烘焙(格式契约见 Calibration::loadGroundMapBin,
    // 钳制到[0,220]x[0,180]由烘焙侧保证), 与 buildGroundMap 产物同构可直接注入。
    // 手动重标定后 bin 会被置 .stale(见 calibrationUpdated 回调), 重启即回落 yml。
    cv::Mat autoMap = Calibration::loadGroundMapBin(exeFilePathStd("groundmap.bin"),
                                                    cv::Size(1920, 1200));
    if (!autoMap.empty()) {
        // 抽查两个像素的映射, 真机日志肉眼核对标定表是否合理
        // (960,600)≈画面中心应映射到场地中心(110,90)附近; (352,600)偏左半场
        cv::Vec2f pc = autoMap.at<cv::Vec2f>(600, 960);
        cv::Vec2f pl = autoMap.at<cv::Vec2f>(600, 352);
        loadCalibSignature();   // 失配自检签名(与 groundmap 同源, 有则周期对照)
        LOGI("VISION", "标定来源=自动bin(groundmap.bin): 像素(960,600)→世界(%.1f,%.1f)cm, "
             "像素(352,600)→世界(%.1f,%.1f)cm", pc[0], pc[1], pl[0], pl[1]);
        vcfg.groundMap = autoMap;
        calibLabel_->setText(QStringLiteral("标定: 自动bin(%1)").arg(
            QFileInfo(exeFilePath("groundmap.bin"))
                .lastModified().toString(QStringLiteral("MM-dd HH:mm"))));
        calibLabel_->setToolTip(QStringLiteral(
            "自动标定表 groundmap.bin 已生效，括号内为该文件的修改时间。\n"
            "手动重标定会将其停用(改名 .stale)。"));
    } else {
        // 尝试加载已保存的标定文件，构建 groundMap
        Calibration savedCalib;
        if (savedCalib.load("calibration.yml")) {
            cv::Mat groundMap = savedCalib.buildGroundMap(cv::Size(1920, 1200));
            if (!groundMap.empty()) {
                vcfg.groundMap = groundMap;
            }
        }
        if (!vcfg.groundMap.empty()) {
            LOGI("VISION", "标定来源=手动yml(calibration.yml)");
            calibLabel_->setText(QStringLiteral("标定: 手动yml(%1)").arg(
                QFileInfo(QStringLiteral("calibration.yml"))
                    .lastModified().toString(QStringLiteral("MM-dd HH:mm"))));
            calibLabel_->setToolTip(QStringLiteral(
                "手动标定 calibration.yml 已生效，括号内为该文件的修改时间。"));
        } else {
            LOGW("VISION", "标定来源=无(bin不可用且yml缺失/构建失败), 视觉退化为像素级近似");
            calibLabel_->setText(QStringLiteral("标定: 无!"));
            calibLabel_->setStyleSheet("color: red; font-weight: bold;");
            calibLabel_->setToolTip(QStringLiteral(
                "没有任何标定，坐标为像素级近似，定位会偏。\n"
                "请跑自动标定(--deploy 部署 groundmap.bin)或在标定页手动标定。"));
        }
    }
    // 视觉调优开关(2026-07-27 提帧率): exe目录 vision_tune.ini 可覆写降噪核。
    // denoiseKernel=0 关中值滤波(省~3ms/帧)——光照好/增益低(噪点哨兵不响)时安全;
    // 高增益噪点大时保持默认3。文件不存在=默认, 零影响。
    {
        QSettings vt(exeFilePath("vision_tune.ini"), QSettings::IniFormat);
        vcfg.edgeRelax = vt.value("edgeRelax", vcfg.edgeRelax).toDouble();   // 暗角带放宽(1=关)
        const int dk = vt.value("denoiseKernel", vcfg.denoiseKernel).toInt();
        if (dk != vcfg.denoiseKernel) {
            vcfg.denoiseKernel = dk;
            LOGI("VISION", "vision_tune.ini: denoiseKernel=%d(默认3, 0=关中值滤波提速)", dk);
        }
    }
    {
        QSettings experiments(exeFilePath("post1442.ini"), QSettings::IniFormat);
        post1442Vision_ = experiments.value("visionFixes", false).toBool();
        vcfg.post1442Fixes = post1442Vision_;
        fieldView_->setPost1442Diagnostics(post1442Vision_);
        LOGI("VISION", "14:42 baseline: post1442 vision fixes=%d", (int)post1442Vision_);
    }
    visionEngine_.initialize(vcfg);
    fieldBoundaryRaw_ = fieldBoundaryFromMap(vcfg.groundMap);   // 标定系原稿(回正重投用)
    boxPolysRaw_ = boxPolysFromMap(vcfg.groundMap);
    fieldView_->setShotProjection(shotProjectionFromMap(vcfg.groundMap,&visionEngine_));
    updateBoundaryOverlay();   // 启动即按已恢复的回正修正投影(不等检查周期)
    gameConfig_.mode = GameMode::MiroSot;
    strategyEngine_.initialize(gameConfig_);
    if (transmitter_ && transmitter_->init()) {
        // 频率跟随"队色"单选(默认黄队 402; 抽签被分蓝方在图像处理区切 418)
        int f = (radioTeamBlue_ && radioTeamBlue_->isChecked()) ? 418 : 402;
        transmitter_->setFrequency(f);
        if (!transmitter_->isConnected() || transmitter_->getFrequency() != f) {
            freqLabel_->setText(QStringLiteral("频率校验失败，未启动发送"));
            LOGE("HAL", "USB340 startup frequency verification failed: %d MHz", f);
            return;
        }
        freqLabel_->setText(QStringLiteral("%1 MHz").arg(f));
        // 起发送线程(2026-07-27): 自此所有 send/stop 经 postSend/postStop 投递
        sendRun_ = true;
        sendThread_ = std::thread(&MainWindow::senderLoop, this);
    } else {
        // ★此前静默吞掉——"点开始比赛车没反应"的头号根因在这里被藏住了
        LOGE("HAL", "USB340 init fail: 发射器初始化失败(桥接/DLL/未插), 比赛指令将无法发出!");
        freqLabel_->setText(QStringLiteral("发射器未连接!"));
        freqLabel_->setStyleSheet("color: red; font-weight: bold;");
        statusBar()->showMessage(
            QStringLiteral("发射器初始化失败——车不会动!详见诊断页"), 0);
    }
}

bool MainWindow::checkReady() {
    if (!camera_) {
        QMessageBox::warning(this, QStringLiteral("错误"), QStringLiteral("相机不可用"));
        return false;
    }
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  setupUI — 还原原版 MFC 布局
// ═══════════════════════════════════════════════════════════════
void MainWindow::setupUI() {
    auto* central = new QWidget(this);
    auto* mainLayout = new QHBoxLayout(central);
    mainLayout->setContentsMargins(4, 4, 4, 4);

    // ═════════════════════════════════════════════════════════
    //  左侧面板
    // ═════════════════════════════════════════════════════════
    auto* leftPanel = new QWidget;
    auto* leftLayout = new QVBoxLayout(leftPanel);
    leftLayout->setContentsMargins(0, 0, 4, 0);
    leftLayout->setSpacing(4);

    // ── 视频画面 (原版: 7,7, 408x255，比例 8:5) ──
    // 最小 600×375，窗口放大时随之扩展（stretch=1 吃掉多余空间，
    // FieldViewWidget 内部等比居中绘制不会变形）
    fieldView_ = new FieldViewWidget(this);
    fieldView_->setMinimumSize(600, 375);
    fieldView_->setStyleSheet("border: 2px solid black; background: black;");
    leftLayout->addWidget(fieldView_, /*stretch=*/1);

    // ── 初始化项目 (原版 GROUPBOX "初始化项目": RGB转换/保存/另存/加载) ──
    auto* initGroup = new QGroupBox(QStringLiteral("初始化项目"));
    auto* initRow = new QHBoxLayout(initGroup);
    initRow->setContentsMargins(8, 4, 8, 4);
    btnRgbH_   = new QPushButton(QStringLiteral("RGB转换"));
    btnSave_   = new QPushButton(QStringLiteral("保存"));
    btnSaveAs_ = new QPushButton(QStringLiteral("另存"));
    btnLoad_   = new QPushButton(QStringLiteral("加载"));
    // 保存=存到默认 colors.yml；另存=选路径；加载=选文件读回（见下方连接）
    btnRgbH_->setToolTip(QStringLiteral("RGB→HSI 查找表已在启动时自动构建(hlut.bin)，此按钮无需手动执行"));
    for (auto* b : {btnRgbH_, btnSave_, btnSaveAs_, btnLoad_}) {
        b->setFixedHeight(24);
        initRow->addStretch();
        initRow->addWidget(b);
    }
    initRow->addStretch();
    leftLayout->addWidget(initGroup);

    // ── 底部控制区（照原版组框划分）──
    auto* ctrlRow = new QHBoxLayout;
    ctrlRow->setSpacing(6);

    // 设备控制 (原版: 7,296, 83x98，4 按钮竖排)
    auto* devGroup = new QGroupBox(QStringLiteral("设备控制"));
    auto* devLayout = new QVBoxLayout(devGroup);
    devLayout->setSpacing(3);
    btnOpen_  = new QPushButton(QStringLiteral("打开设备"));
    btnClose_ = new QPushButton(QStringLiteral("关闭设备"));
    btnStart_ = new QPushButton(QStringLiteral("开始实时显示"));
    btnStop_  = new QPushButton(QStringLiteral("停止实时显示"));
    devLayout->addWidget(btnOpen_);
    devLayout->addWidget(btnClose_);
    devLayout->addWidget(btnStart_);
    devLayout->addWidget(btnStop_);
    ctrlRow->addWidget(devGroup, 1);   // 底部四列均分多余宽度(窗口放大自适应)

    // 触发控制 + 帧数显示（原版这两组竖向相邻: 96,296 与 95,338）
    auto* trigCol = new QVBoxLayout;
    auto* trigGroup = new QGroupBox(QStringLiteral("触发控制"));
    auto* trigLayout = new QGridLayout(trigGroup);
    trigLayout->setSpacing(3);
    trigLayout->addWidget(new QLabel(QStringLiteral("触发模式")), 0, 0);
    cmbTrigger_ = new QComboBox;
    cmbTrigger_->addItems({QStringLiteral("关"), QStringLiteral("开")});
    trigLayout->addWidget(cmbTrigger_, 0, 1);
    btnSoft_ = new QPushButton(QStringLiteral("发软触发命令"));
    trigLayout->addWidget(btnSoft_, 1, 0, 1, 2);
    trigCol->addWidget(trigGroup);

    auto* fpsGroup = new QGroupBox(QStringLiteral("帧数显示"));
    auto* fpsLayout = new QGridLayout(fpsGroup);
    fpsLayout->setSpacing(3);
    auto makeRateRow = [&](const QString& label, int row, QLineEdit*& edit) {
        fpsLayout->addWidget(new QLabel(label), row, 0);
        edit = new QLineEdit("0");
        edit->setReadOnly(true);
        edit->setFixedWidth(56);
        fpsLayout->addWidget(edit, row, 1);
    };
    makeRateRow(QStringLiteral("采集"), 0, editCapRate_);
    makeRateRow(QStringLiteral("处理"), 1, editProcRate_);
    makeRateRow(QStringLiteral("丢帧"), 2, editLostFrame_);
    trigCol->addWidget(fpsGroup);
    ctrlRow->addLayout(trigCol, 1);

    // 基本参数设置 + 白平衡调节（原版竖向相邻: 206,297 与 206,339）
    auto* paramCol = new QVBoxLayout;
    auto* paramGroup = new QGroupBox(QStringLiteral("基本参数设置"));
    auto* paramLayout = new QGridLayout(paramGroup);
    paramLayout->setSpacing(3);
    paramLayout->addWidget(new QLabel(QStringLiteral("曝光")), 0, 0);
    editShutter_ = new QLineEdit("1000");
    editShutter_->setFixedWidth(64);
    paramLayout->addWidget(editShutter_, 0, 1);
    paramLayout->addWidget(new QLabel(QStringLiteral("增益")), 1, 0);
    editGain_ = new QLineEdit("0");
    editGain_->setFixedWidth(64);
    paramLayout->addWidget(editGain_, 1, 1);
    paramCol->addWidget(paramGroup);

    // 白平衡调节（接入大恒白平衡接口：自动白平衡 关/开 + 手动系数）
    auto* wbGroup = new QGroupBox(QStringLiteral("白平衡调节"));
    auto* wbLayout = new QGridLayout(wbGroup);
    wbLayout->setSpacing(3);
    wbLayout->addWidget(new QLabel(QStringLiteral("自动白平衡")), 0, 0);
    cmbAwb_ = new QComboBox;
    cmbAwb_->addItems({QStringLiteral("关"), QStringLiteral("单次校准")});
    cmbAwb_->setToolTip(QStringLiteral(
        "单次校准：对准白纸/灰卡后选择，相机做一次白平衡并锁定，之后不再变。\n"
        "颜色识别要求白平衡固定，故不提供连续自动模式。"));
    wbLayout->addWidget(cmbAwb_, 0, 1);
    wbLayout->addWidget(new QLabel(QStringLiteral("白平衡系数")), 1, 0);
    editWbRatio_ = new QLineEdit("1.0");
    editWbRatio_->setFixedWidth(56);
    wbLayout->addWidget(editWbRatio_, 1, 1);
    // Bayer 解码排列（现场调试）：黄车显示成蓝色多半是解码排列不对(R↔B 交换)，
    // 挨个切换看哪个黄车正常。"自动"=用相机上报格式。
    wbLayout->addWidget(new QLabel(QStringLiteral("Bayer排列")), 2, 0);
    cmbBayer_ = new QComboBox;
    cmbBayer_->addItems({QStringLiteral("自动"), "RG", "BG", "GB", "GR"});
    cmbBayer_->setCurrentIndex(2);            // 默认 BG（本机大恒实测 BGGR）
    bayerOverride_ = cv::COLOR_BayerBG2BGR;   // 与下拉框默认档一致（setCurrentIndex
                                              // 在连接信号前调用，不会触发处理器）
    cmbBayer_->setToolTip(QStringLiteral(
        "相机拜耳阵列解码方式。黄色被显示成蓝色时逐个切换，选让黄车正常的那个。"));
    wbLayout->addWidget(cmbBayer_, 2, 1);
#ifndef FIRA_HAS_DAHENG
    cmbAwb_->setEnabled(false);       // 非大恒构建：无相机白平衡接口
    editWbRatio_->setEnabled(false);
#endif
    paramCol->addWidget(wbGroup);
    ctrlRow->addLayout(paramCol, 1);

    // 图像处理 + 图像保存 + 数据输出（原版: 343,297 起竖向三组）
    auto* imgCol = new QVBoxLayout;
    auto* imgGroup = new QGroupBox(QStringLiteral("图像处理"));
    auto* imgLayout = new QVBoxLayout(imgGroup);
    chkImprove_ = new QCheckBox(QStringLiteral("图像质量提升"));
    imgLayout->addWidget(chkImprove_);
    imgCol->addWidget(imgGroup);

    auto* saveGroup = new QGroupBox(QStringLiteral("图像保存"));
    auto* saveLayout = new QVBoxLayout(saveGroup);
    // 存当前帧(2026-07-20, 自动标定开发用): 下一帧管线里把 BGR 原图存 PNG 到
    // calib_data/(无则退回exe目录)。imencode+QFile 写盘——中文/含空格路径安全。
    auto* btnSaveFrame = new QPushButton(QStringLiteral("存当前帧"));
    btnSaveFrame->setToolTip(QStringLiteral(
        "把当前相机画面原图存为 PNG(calib_data/frame_时间戳.png)。\n"
        "用途: 自动标定开发样本/现场留档。畸变未校正的原始画面。"));
    connect(btnSaveFrame, &QPushButton::clicked, this, [this] {
        saveFrameRequested_ = true;
        statusBar()->showMessage(QStringLiteral("将保存下一帧画面…"), 2000);
    });
    saveLayout->addWidget(btnSaveFrame);
    chkDataPrep_ = new QCheckBox(QStringLiteral("初始预备数据输出"));
    chkDataGame_ = new QCheckBox(QStringLiteral("比赛数据输出"));
    chkDataGame_->setToolTip(QStringLiteral(
        "逐帧录制 球/我方5车(含车号朝向)/对手5车/轮速指令 → match_record.jsonl\n"
        "(追加模式, 起止带时间戳)。真机实战日志是世界模型下一轮进化的原料:\n"
        "回放复盘/失球题库/对手风格库/重训分类器都从这个文件来。"));
    saveLayout->addWidget(chkDataPrep_);
    saveLayout->addWidget(chkDataGame_);
    connect(chkDataGame_, &QCheckBox::toggled, this, [this](bool on) {
        if (on) {
            dataRecorder_.start();
            statusBar()->showMessage(dataRecorder_.isRecording()
                ? QStringLiteral("比赛数据录制中 → match_record.jsonl(仅比赛进行时写帧)")
                : QStringLiteral("录制启动失败: match_record.jsonl 打不开"), 5000);
            if (!dataRecorder_.isRecording()) chkDataGame_->setChecked(false);
        } else {
            int nf = dataRecorder_.frameCount();
            dataRecorder_.stop();
            statusBar()->showMessage(
                QStringLiteral("录制结束, 本段 %1 帧").arg(nf), 5000);
        }
    });
    // 默认开启录制(2026-07-15 用户要求: 真机首战忘勾, 整场标注数据空手而归)。
    // 放在 connect 之后 → toggled 处理器真启动录制器; 只比赛时写帧, 平时零开销。
    chkDataGame_->setChecked(true);
    imgCol->addWidget(saveGroup);

    // ── 队色/频率 ──
    // 比赛日抽签定色: 黄方发射 402MHz, 蓝方 418MHz(老版 line 368 约定)。
    // 此前 402 硬编码, 被分蓝方只能改源码重编译且忘改不报错(车收不到指令)。
    // 2026-07-15: 采色页"互换黄蓝"按钮并入本单选——切队色时频率/TEAM-OPP阈值/
    // 画面标注三处自动同步(此前三步手动, 忘点互换=全场识别反色)。
    auto* teamGroup = new QGroupBox(QStringLiteral("队色(发射频率)"));
    auto* teamLayout = new QVBoxLayout(teamGroup);
    radioTeamYellow_ = new QRadioButton(QStringLiteral("黄队 402MHz"));
    radioTeamBlue_   = new QRadioButton(QStringLiteral("蓝队 418MHz"));
    QSettings teamSettings(exeFilePath("team.ini"), QSettings::IniFormat);
    const bool savedBlue = teamSettings.value("blue", false).toBool();
    radioTeamBlue_->setChecked(savedBlue);
    radioTeamYellow_->setChecked(!savedBlue);
    teamGroup->setToolTip(QStringLiteral(
        "抽签换色时切这里: 发射频率、采色阈值(TEAM↔OPP 自动对调)、画面标注色\n"
        "一键同步。之后只需再核对比赛页的半场选择。"));
    teamLayout->addWidget(radioTeamYellow_);
    teamLayout->addWidget(radioTeamBlue_);
    imgCol->addWidget(teamGroup);
    auto applyTeamFreq = [this] {
        bool blue = radioTeamBlue_ && radioTeamBlue_->isChecked();
        int f = blue ? 418 : 402;
        if (transmitter_) {
            transmitter_->setFrequency(f);
            if (!transmitter_->isConnected() || transmitter_->getFrequency() != f) {
                freqLabel_->setText(QStringLiteral("切频失败，请停止测试"));
                LOGE("HAL", "队色切换失败: 请求 %d MHz", f);
                return;
            }
        }
        QSettings teamSettings(exeFilePath("team.ini"), QSettings::IniFormat);
        teamSettings.setValue("blue", blue);
        freqLabel_->setText(QStringLiteral("%1 MHz").arg(f));
        // 画面标注跟随队色: 我方号圈用我方色, 对手圆点用对方色。
        // 蓝用浅蓝(135,206,250): 感知亮度 190>150 → 号字自动黑字, 蓝队=浅蓝底黑字
        const QColor yellow(255, 255, 0), blueC(135, 206, 250);
        if (fieldView_)
            fieldView_->setTeamColors(blue ? blueC : yellow, blue ? yellow : blueC);
        // 采色阈值随队色对调(取代旧"互换黄蓝"按钮): TEAM↔OPP 整行(含附加小盒),
        // 经 thresholdsChanged 即时下发视觉引擎并武装 colors.yml 自动保存。
        if (colorTuner_) colorTuner_->setTeamIsYellow(!blue);
        LOGI("HAL", "队色切换: %s, 发射频率 %d MHz, 阈值/标注已同步",
             blue ? "蓝队" : "黄队", f);
    };
    connect(radioTeamYellow_, &QRadioButton::toggled, this, [applyTeamFreq](bool on) {
        if (on) applyTeamFreq();
    });
    connect(radioTeamBlue_, &QRadioButton::toggled, this, [applyTeamFreq](bool on) {
        if (on) applyTeamFreq();
    });
    ctrlRow->addLayout(imgCol, 1);

    // (2026-07-15 撤掉尾部 addStretch: 它把放大后的多余宽度全吃掉, 四列钉在最小宽
    //  → 右侧大空隙。改为四列 stretch=1 均分, 窗口放大时组框自适应变宽。)
    leftLayout->addLayout(ctrlRow);
    // （不加尾部 stretch：多余的纵向空间全部给视频画面）

    // ═════════════════════════════════════════════════════════
    //  右侧属性页 (原版: 422,7, 276x388)
    // ═════════════════════════════════════════════════════════
    tabWidget_ = new QTabWidget;
    // 原版属性页 276 DLU ≈ 420px。定宽改最小宽(2026-07-20 用户实锤: 窗口放大
    // 时右侧纹丝不动、左侧独吞拉成超宽), 现与视频区按 5:2 分摊新增宽度。
    tabWidget_->setMinimumWidth(420);
    auto* calibWidget = new CameraCalibWidget(this);
    calibWidget_ = calibWidget;   // 一键标定进度回显/按钮禁用需要成员指针
    tabWidget_->addTab(calibWidget, QStringLiteral("标定"));
    colorTuner_ = new ColorTunerWidget(this);
    tabWidget_->addTab(colorTuner_, QStringLiteral("采色"));   // 原版页名"采色"
    auto* gameControl = new GameControlWidget(this);
    gameControl_ = gameControl;
    tabWidget_->addTab(gameControl, QStringLiteral("比赛"));
    std13Panel_ = new Std13Widget(this);
    tabWidget_->addTab(std13Panel_, QStringLiteral("13取7"));
    tuningTrials_=new TuningTrialsWidget(this);
    tabWidget_->addTab(tuningTrials_,QStringLiteral("调参评分"));
    connect(tuningTrials_,&TuningTrialsWidget::applyRequested,this,[this](double r,int l,int c,int s){
        if(isRunning_||isHoming_){statusBar()->showMessage(QStringLiteral("请先停止比赛/归位再回填参数"),3000);return;}
        std13Panel_->applyTrialParameters(r,l,c,s);tabWidget_->setCurrentWidget(std13Panel_);
    });
    connect(tuningTrials_,&TuningTrialsWidget::boundsRequested,this,[this](double r0,double r1,int l0,int l1,int c0,int c1,int s0,int s1){
        if(isRunning_||isHoming_)return;
        std13Panel_->setTrialBounds(r0,r1,l0,l1,c0,c1,s0,s1);
    });
    tuningTrials_->restoreBounds();
    struct AutoTrainingState{bool enabled=false;int phase=0,count=0; qint64 phaseStart=0,stableSince=0;QString waitReason;};
    auto training=std::make_shared<AutoTrainingState>();auto* trainingTimer=new QTimer(this);trainingTimer->setInterval(200);
    const auto disableTraining=[this,training,trainingTimer](const QString& reason){training->enabled=false;trainingTimer->stop();if(isRunning_||isHoming_)onStopGame();auto best=tuningTrials_->endAdaptiveSession();if(!best.isEmpty())std13Panel_->applyTrialParameters(best["radius"].toDouble(),best["line"].toInt(),best["circle"].toInt(),best["shoot"].toInt());if(auto* button=tuningTrials_->findChild<QPushButton*>("autoTrainingToggle")){QSignalBlocker blocker(button);button->setChecked(false);button->setText(QStringLiteral("开始自动调参（到禁区前沿结束）"));}if(auto* count=tuningTrials_->findChild<QSpinBox*>("autoTrialLimit"))count->setEnabled(true);LOGI("TUNING","%s",reason.toUtf8().constData());statusBar()->showMessage(reason,15000);};
    connect(tuningTrials_,&TuningTrialsWidget::autoTrainingRequested,this,[this,training,trainingTimer,disableTraining](bool enabled){
        if(!enabled){disableTraining(QStringLiteral("自动调参已停止"));return;}
        if(isRunning_||isHoming_||!std13Panel_->enabled()||std13Panel_->selectedCount()!=7||!transmitter_||!transmitter_->isConnected()||QDateTime::currentMSecsSinceEpoch()-lastVision_.hostCaptureUtcMs>500){disableTraining(QStringLiteral("自动训练未启动：需停止当前比赛、启用标准动作、选7点、连接设备并看到执行车"));return;}
        if(auto* autoRating=tuningTrials_->findChild<QCheckBox*>("autoRuleRating"))autoRating->setChecked(true);
        if(auto* rescore=tuningTrials_->findChild<QPushButton*>("rescoreAllTrials"))rescore->click();
        training->enabled=true;training->count=0;training->phase=0;training->phaseStart=QDateTime::currentMSecsSinceEpoch();training->stableSince=0;training->waitReason.clear();
        tuningTrials_->beginAdaptiveSession(std13Panel_->params());
        auto p=tuningTrials_->nextTrialParameters();std13Panel_->applyTrialParameters(p["radius"].toDouble(),p["line"].toInt(),p["circle"].toInt(),p["shoot"].toInt());onResetGame();trainingTimer->start();
    });
    auto advanceTraining=[this,training,disableTraining]{
        if(!training->enabled)return;const qint64 now=QDateTime::currentMSecsSinceEpoch();
        bool robotSeen=false;for(int i=0;i<lastVision_.numOurRobots;++i)if(lastVision_.robotIDs[i]+1==std13Panel_->params().robotNo)robotSeen=true;
        const bool healthy=transmitter_&&transmitter_->isConnected()&&now-lastVision_.hostCaptureUtcMs<=1000&&robotSeen;
        if(!healthy){
            training->stableSince=0;
            if(training->phase!=2){onStopGame();training->phase=2;training->stableSince=0;LOGI("TUNING","通信/视觉暂失，停车等待恢复，保留自动批次");}
            statusBar()->showMessage(QStringLiteral("自动调参等待：通信/视觉或执行车恢复后继续，可手动停止"));return;
        }
        if(training->phase==2){
            if(!training->stableSince)training->stableSince=now;if(now-training->stableSince<1500)return;
            auto p=tuningTrials_->nextTrialParameters();std13Panel_->applyTrialParameters(p["radius"].toDouble(),p["line"].toInt(),p["circle"].toInt(),p["shoot"].toInt());
            onResetGame();training->phase=0;training->phaseStart=now;training->stableSince=0;return;
        }
        if(training->phase==0){
            // Selected coordinates define the course; opponent color recognition is not
            // a prerequisite for starting the fixed-coordinate legacy controller.
            QString wait;
            if(!std13Runner_.status().homeArrived)wait=QStringLiteral("执行车尚未完成归位");
            if(!isHoming_){disableTraining(QStringLiteral("自动训练停止：归位已取消"));return;}
            if(now-training->phaseStart>20000&&!wait.isEmpty())wait=QStringLiteral("归位较慢，继续等待；可手动停止检查");
            if(!wait.isEmpty())training->stableSince=0;
            else {
                if(!training->stableSince)training->stableSince=now;
                if(now-training->stableSince<1500)wait=QStringLiteral("归位完成，确认车稳定（1.5秒）");
            }
            if(wait!=training->waitReason){
                training->waitReason=wait;
                const auto message=wait.isEmpty()?QStringLiteral("自动调参：归位确认完成，开始第%1场").arg(training->count+1):QStringLiteral("自动调参等待：")+wait;
                statusBar()->showMessage(message);
                if(auto* label=tuningTrials_->findChild<QLabel*>("adaptiveDecision"))label->setText(message);
                LOGI("TUNING", "%s", message.toUtf8().constData());
            }
            if(!wait.isEmpty())return;
            onStartGame();if(!isRunning_){disableTraining(QStringLiteral("自动训练启动失败"));return;}training->phase=1;training->phaseStart=now;
        }else{
            if(!isRunning_){disableTraining(QStringLiteral("自动训练已被手动停止"));return;}
            if(tuningTrials_->reachedBall()||now-training->phaseStart>=60000){
                onStopGame();++training->count;
                if(tuningTrials_->adaptiveTargetReached()){disableTraining(QStringLiteral("自动调参完成：单场≤10秒、7个有效绕圈且无视觉碰撞候选；实际接触仍待复核"));return;}
                auto p=tuningTrials_->nextTrialParameters();if(p["halt"].toBool()){disableTraining(p["decision_reason"].toString());return;}std13Panel_->applyTrialParameters(p["radius"].toDouble(),p["line"].toInt(),p["circle"].toInt(),p["shoot"].toInt());onResetGame();training->phase=0;training->phaseStart=now;training->stableSince=0;
            }
        }
    };
    connect(trainingTimer,&QTimer::timeout,this,advanceTraining);
    connect(tuningTrials_,&TuningTrialsWidget::ballArrivalRecorded,this,advanceTraining,Qt::QueuedConnection);
    connect(std13Panel_,&Std13Widget::shotTuningChanged,this,[this]{
        auto parameters=std13Panel_->params();
        fieldView_->setShotPreview(parameters,gameControl_->fieldHalf()==FieldHalf::Right);
        if(isRunning_ && std13Active_)fieldView_->setExpectedOrder(QString::fromStdString(std13Runner_.status().order));
    });
    // ── 诊断页 = 离线规则卡片(秒级/无网可用) + AI 深度分析(同一页, 上下布局) ──
    // 规则卡片是 AI 分析的素材来源(snapshotText)与比赛场馆无网时的保底, 二者互补。
    // AI 配置: exe 目录 ai_config.ini(key/url/model) 或环境变量 FIRA_AI_*。
    diagPanel_ = new DiagnosticsPanel(this);
    auto* diagTab = new QWidget;
    {
        auto* dLay = new QVBoxLayout(diagTab);
        dLay->setContentsMargins(4, 4, 4, 4);
        dLay->addWidget(diagPanel_, /*stretch*/3);
        auto* btnAnalyze = new QPushButton(QStringLiteral("⤵ AI 一键分析上述问题"));
        btnAnalyze->setToolTip(QStringLiteral(
            "把问题卡片、WARN/ERROR 日志尾、运行状态打包发给大模型, 返回排查步骤。\n"
            "配置: exe 目录 ai_config.ini(key=密钥) 或环境变量 FIRA_AI_KEY。"));
        dLay->addWidget(btnAnalyze);
        aiPanel_ = new AIPanelWidget(diagTab);
        dLay->addWidget(aiPanel_, /*stretch*/2);
        connect(aiPanel_, &AIPanelWidget::messageSent, this,
                [this](const QString& msg) { sendAIRequest(msg); });
        connect(btnAnalyze, &QPushButton::clicked, this, [this] {
            aiPanel_->addUserMessage(QStringLiteral("[一键分析]"));
            aiPanel_->setProcessing(true);
            sendAIRequest(QStringLiteral(
                "请分析当前诊断信息, 判断最可能的故障根因(车不动/识别问题/发射器问题等), "
                "给出按优先级排序的排查步骤, 简洁中文回答。"));
        });
    }
    int diagIdx = tabWidget_->addTab(diagTab, QStringLiteral("诊断"));
    // 有 ERROR 时"诊断"标签加"●"红点提示，无则复原（加分项）
    connect(diagPanel_, &DiagnosticsPanel::errorCountChanged, this,
            [this, diagIdx](int n) {
                tabWidget_->setTabText(diagIdx,
                    n > 0 ? QStringLiteral("● 诊断") : QStringLiteral("诊断"));
                if (tabWidget_->tabBar())
                    tabWidget_->tabBar()->setTabTextColor(diagIdx,
                        n > 0 ? QColor(192, 57, 43) : QColor());
            });

    // 窗口拉宽时新增空间按 5:2 分给 视频区:属性页(此前属性页定宽不动,
    // 视频区独吞导致比例失衡)
    mainLayout->addWidget(leftPanel, /*stretch=*/5);
    mainLayout->addWidget(tabWidget_, /*stretch=*/2);

    setCentralWidget(central);

    // ── 状态栏 ──
    fpsLabel_   = new QLabel(QStringLiteral("帧率: --"));
    freqLabel_  = new QLabel(QStringLiteral("402 MHz"));
    stateLabel_ = new QLabel(QStringLiteral("已停止"));
    calibLabel_ = new QLabel(QStringLiteral("标定: --"));
    statusBar()->addPermanentWidget(calibLabel_);
    statusBar()->addPermanentWidget(stateLabel_);
    statusBar()->addPermanentWidget(fpsLabel_);
    statusBar()->addPermanentWidget(freqLabel_);
    applyTeamFreq();

    // ── 定时器(2026-07-27 解除帧率上限): 5ms 高频拍, 实际节拍由相机帧率驱动
    // (grab() 阻塞等下一帧≤20ms+排空取最新)——相机自动帧率(曝光决定)跑多快, 视觉/
    // 显示就跟多快。策略+发车不随此提速: runPipeline 内锁 40ms 墙钟节拍(25Hz 时序
    // 语义逐位保留, 见 kStratPeriodMs)。 ──
    grabTimer_ = new QTimer(this);
    // 精确定时器(2026-07-17): Windows 默认 CoarseTimer 15.6ms 颗粒+5%容差,
    // 40ms 档实测被拖到 52-67ms; PreciseTimer 走多媒体时钟, 环时对齐设计值。
    // 高速环开关(2026-07-27 用户令"先全部关掉"): vision_tune.ini fastLoop=1 →
    // 5ms拍(相机节拍驱动)+视觉流水线+策略每帧(原版语义); 默认0=稳态40ms/25Hz,
    // 与提速改造前行为一致(视觉算法优化保留=纯赢)。
    {
        QSettings vt(exeFilePath("vision_tune.ini"), QSettings::IniFormat);
        fastLoop_ = vt.value("fastLoop", 0).toInt() != 0;
        quietVision_ = vt.value("quietVision", 0).toInt() != 0;
        debugGameLogCfg_ = vt.value("debugGameLog", 1).toInt() != 0;
        strategyHz_ = vt.value("strategyHz", 25).toInt();
        if (strategyHz_ < 5 || strategyHz_ > 150) strategyHz_ = 25;
        if (fastLoop_) LOGI("UI", "高速环已开(vision_tune.ini fastLoop=1): 5ms拍+流水线+策略每帧");
        if (quietVision_) fira::VisionEngine::setQuietMode(true);   // 常静默: 省逐帧诊断I/O
    }
    grabTimer_->setTimerType(Qt::PreciseTimer);
    // 1ms(2026-07-27 深夜): 5ms拍在每帧垫平均~2.5ms轮询等待(70fps实测的主要残差);
    // 1ms拍下收割/提交近零延迟, 节奏完全交给相机出帧。每拍空转只查一次future/抓帧, 极轻。
    grabTimer_->setInterval(fastLoop_ ? 1 : 40);
    connect(grabTimer_, &QTimer::timeout, this, &MainWindow::onGrabTick);

    // ── 信号连接 ──
    connect(btnOpen_,  &QPushButton::clicked, this, &MainWindow::onOpenDevice);
    connect(btnClose_, &QPushButton::clicked, this, &MainWindow::onCloseDevice);
    // 曝光/增益 → 大恒相机（原 OnBnClickedShutter/Gain；仅硬件驱动编译时有效）
#ifdef FIRA_HAS_DAHENG
    connect(editShutter_, &QLineEdit::editingFinished, this, [this]() {
        if (auto* dc = dynamic_cast<hal::DahengCamera*>(camera_.get())) {
            bool ok = dc->setExposure(editShutter_->text().toDouble());
            statusBar()->showMessage(ok ? QStringLiteral("曝光已设置")
                                        : QStringLiteral("曝光设置失败（设备未打开？）"), 2000);
        }
    });
    connect(editGain_, &QLineEdit::editingFinished, this, [this]() {
        if (auto* dc = dynamic_cast<hal::DahengCamera*>(camera_.get())) {
            double requested = editGain_->text().toDouble();
            double applied = requested;
            bool ok = dc->setGain(requested, &applied);
            if (ok && std::abs(applied - requested) > 1e-6) {
                editGain_->setText(QString::number(applied, 'g', 4));
                statusBar()->showMessage(
                    QStringLiteral("增益超出相机支持范围，已夹到 %1 dB").arg(applied), 3000);
            } else {
                statusBar()->showMessage(ok ? QStringLiteral("增益已设置")
                                            : QStringLiteral("增益设置失败（设备未打开？）"), 2000);
            }
        }
    });
    // 自动白平衡 关(0)/单次校准(1) → 大恒 GX_ENUM_BALANCE_WHITE_AUTO
    connect(cmbAwb_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (auto* dc = dynamic_cast<hal::DahengCamera*>(camera_.get())) {
            bool ok = dc->setAutoWhiteBalance(idx == 1);
            statusBar()->showMessage(
                ok ? (idx == 1 ? QStringLiteral("白平衡：已按当前画面单次校准并锁定")
                               : QStringLiteral("白平衡：关（系数复位中性 1.0）"))
                   : QStringLiteral("白平衡设置失败（设备未打开 / 非彩色相机？）"), 2500);
        }
    });
    // 白平衡系数（自动关时手动设红/蓝通道）→ GX_FLOAT_BALANCE_RATIO
    connect(editWbRatio_, &QLineEdit::editingFinished, this, [this]() {
        if (auto* dc = dynamic_cast<hal::DahengCamera*>(camera_.get())) {
            bool ok = dc->setWhiteBalanceRatio(editWbRatio_->text().toDouble());
            statusBar()->showMessage(ok ? QStringLiteral("白平衡系数已设置")
                                        : QStringLiteral("白平衡系数设置失败"), 2000);
        }
    });
#endif
    // Bayer 排列下拉：自动/RG/BG/GB/GR → 运行时覆盖 demosaic 转换码。
    // 走软件 demosaic，与是否大恒构建无关，故放在 #ifdef 外。
    connect(cmbBayer_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        switch (idx) {
            case 1: bayerOverride_ = cv::COLOR_BayerRG2BGR; break;
            case 2: bayerOverride_ = cv::COLOR_BayerBG2BGR; break;
            case 3: bayerOverride_ = cv::COLOR_BayerGB2BGR; break;
            case 4: bayerOverride_ = cv::COLOR_BayerGR2BGR; break;
            default: bayerOverride_ = 0; break;   // 自动：用相机检测值
        }
        statusBar()->showMessage(
            idx == 0 ? QStringLiteral("Bayer排列：自动（相机上报）")
                     : QStringLiteral("Bayer排列：%1").arg(cmbBayer_->currentText()), 2000);
    });
    connect(btnStart_, &QPushButton::clicked, this, &MainWindow::onStartGrab);
    connect(btnStop_,  &QPushButton::clicked, this, &MainWindow::onStopGrab);
    connect(btnSoft_,  &QPushButton::clicked, this, &MainWindow::onSoftTrigger);
    connect(gameControl, &GameControlWidget::startGame, this, &MainWindow::onStartGame);
    connect(gameControl, &GameControlWidget::stopGame,  this, &MainWindow::onStopGame);
    connect(gameControl, &GameControlWidget::resetGame, this, &MainWindow::onResetGame);
    // 手动遥控 → 发射器（单车指令，其余车速置 0；对应老版策略页的调试功能）
    connect(gameControl, &GameControlWidget::manualCommand, this,
            [this](int robotNo, int left, int right) {
        if (!transmitter_ || !transmitter_->isConnected()) {
            statusBar()->showMessage(QStringLiteral("发射器未连接，手动指令未发送"), 2000);
            return;
        }
        WheelVelocity cmds[5] = {};
        if (robotNo >= 0 && robotNo < 5) {
            cmds[robotNo] = WheelVelocity(left, right);
        }
        // 【用户令 2026-07-24】手动遥控发【原始指令】, 不过轮差补偿——手动是调试
        // 工具, 发什么就得是什么。补偿仅保留在策略发送路径(治比赛中跑偏)。
        postSend(cmds);   // 经发送线程(HID阻塞不占UI)
        // 手动指令入日志(2026-07-19): 静摩擦标定的自我标注——发的什么值、几点几分,
        // 与逐帧视觉位置日志对齐后即可客观反推阈值, 操作员无需手工记录
        LOGI("HAL", "手动遥控: 车%d L=%d R=%d", robotNo + 1, left, right);
    });
    connect(this, &MainWindow::frameProcessed, fieldView_, &FieldViewWidget::updateOverlay);
    connect(this,&MainWindow::frameProcessed,this,[this](const VisionResult&){
        auto parameters=std13Panel_->params();
        fieldView_->setShotPreview(parameters,gameControl_->fieldHalf()==FieldHalf::Right);
        if(isRunning_ && std13Active_)fieldView_->setExpectedOrder(QString::fromStdString(std13Runner_.status().order));
    });
    // 颜色页阈值 → 视觉引擎（原版 OnHScroll 里直接写 pMain->HSIThreshold）
    connect(colorTuner_, &ColorTunerWidget::thresholdsChanged, this,
            [this](const ColorThresholdTable& t) {
                visionEngine_.setThresholds(t);
                autoSaveArmed_ = true;   // 阈值刚改动，等下次识别到 5 车时自动落盘
            });

    // ── 颜色采样拖选（原 m_Rect 机制）──
    // 主画面拖出的选区 → 颜色页放大区
    connect(fieldView_, &FieldViewWidget::regionSelected,
            colorTuner_, &ColorTunerWidget::setSelectedRegion);
    // 主画面单击某点 → 颜色页在该点采样一小块并自动设阈值（免拖选）
    connect(fieldView_, &FieldViewWidget::sampleAtPixel,
            colorTuner_, &ColorTunerWidget::sampleAround);
    // ── 标定页 ↔ 主画面（原 CPropBoundset：十字准线 + 记录点显示）──
    // 准线/记录点变化 → 画到主画面
    connect(calibWidget, &CameraCalibWidget::overlayChanged,
            fieldView_, &FieldViewWidget::setCalibOverlay);
    // 点击画面（非拖选模式，源图像坐标）→ 准线粗定位
    connect(fieldView_, &FieldViewWidget::pixelClicked, this, [this, calibWidget](QPoint p) {
        if (tabWidget_->currentWidget() == calibWidget) calibWidget->setCrosshair(p);
    });
    // 一键自动标定(2026-07-20): 流程编排在 startAutoCalib(相机帧/引擎/状态栏都在本类)
    connect(calibWidget, &CameraCalibWidget::autoCalibRequested,
            this, &MainWindow::startAutoCalib);
    connect(calibWidget, &CameraCalibWidget::parallaxCalibRequested,
            this, &MainWindow::calibrateParallax);
    // 标定成功 → 构建 groundMap → 注入视觉引擎
    connect(calibWidget, &CameraCalibWidget::calibrationUpdated, this, [this](const CameraParams&) {
        // ── 手动标定覆盖语义: 用户手动重标定的意图必须赢过自动标定表 ──
        // 若存在自动标定 groundmap.bin, 改名为 .stale(可恢复, 不删)——否则
        // 下次重启会被启动优先级(自动bin优先)盖回去。已存在同名 .stale 先删,
        // 否则 Windows 上 std::rename 会失败。
        if (std::ifstream(exeFilePathStd("groundmap.bin")).good()) {
            std::remove(exeFilePathStd("groundmap.bin.stale").c_str());
            if (std::rename(exeFilePathStd("groundmap.bin").c_str(),
                            exeFilePathStd("groundmap.bin.stale").c_str()) == 0) {
                LOGW("VISION", "手动标定生效, 自动标定表已置为 groundmap.bin.stale"
                     "(重启后不再覆盖, 需要时改回名即可恢复)");
            } else {
                LOGW("VISION", "手动标定生效, 但 groundmap.bin 改名 .stale 失败"
                     "(文件被占用?), 重启后自动标定表仍会优先!");
                // 现场操作员必须当场知道(仅 WARN 会被日志流冲掉): 这次手动
                // 标定重启后会被自动标定表盖回去。
                QMessageBox::warning(this, QStringLiteral("自动标定表未能停用"),
                    QStringLiteral(
                        "手动标定已生效，但 groundmap.bin 改名 .stale 失败"
                        "（文件被其他程序占用？）。\n\n"
                        "重启后自动标定表会再次覆盖本次手动标定！\n"
                        "请关闭占用该文件的程序，然后手动把 groundmap.bin "
                        "改名或删除，再重启软件。"));
            }
        }
        // 全程 try/catch：groundMap 构建/注入涉及 OpenCV，任何数值异常
        // 都不允许炸掉程序（只提示"参数已保存"降级）。
        try {
            Calibration calib;
            if (calib.load("calibration.yml")) {
                cv::Mat groundMap = calib.buildGroundMap(cv::Size(1920, 1200));
                if (!groundMap.empty()) {
                    VisionEngine::Config vcfg = visionEngine_.config();
                    vcfg.groundMap = groundMap;
                    visionEngine_.initialize(vcfg);
                    // 标定来源已切换到手动 yml，常驻指示同步(清掉可能的红色"无")
                    calibLabel_->setText(QStringLiteral("标定: 手动yml(%1)").arg(
                        QDateTime::currentDateTime().toString(QStringLiteral("MM-dd HH:mm"))));
                    calibLabel_->setStyleSheet(QString());
                    calibLabel_->setToolTip(QStringLiteral(
                        "手动标定 calibration.yml 已生效，括号内为标定完成时间。"));
                    statusBar()->showMessage(QStringLiteral("相机标定完成，groundMap 已注入视觉引擎"), 5000);
                    return;
                }
            }
        } catch (const std::exception& e) {
            LOGE("UI", "groundMap build failed: %s", e.what());
        }
        statusBar()->showMessage(QStringLiteral("相机标定完成，参数已保存"), 5000);
    });

    // 按激活页切换主画面交互模式：采色页=拖选，标定页=十字准线
    connect(tabWidget_, &QTabWidget::currentChanged, this, [this, calibWidget](int) {
        fieldView_->setSelectionEnabled(tabWidget_->currentWidget() == colorTuner_);
        fieldView_->setCalibVisible(tabWidget_->currentWidget() == calibWidget);
    });
    fieldView_->setCalibVisible(tabWidget_->currentWidget() == calibWidget);  // 初始状态（标定页默认在最前）

    // ── 初始化项目按钮：颜色阈值 保存/另存/加载 ──
    // RGB转换：新版启动时已自动构建 RGB→HSI 查找表(hlut.bin)，无需手动执行。
    connect(btnRgbH_, &QPushButton::clicked, this, [this]() {
        statusBar()->showMessage(
            QStringLiteral("RGB→HSI 查找表已在启动时自动构建(hlut.bin)，无需手动转换"), 3000);
    });
    // 保存 → 默认 colors.yml；另存 → 选路径；加载 → 选文件读回。
    connect(btnSave_, &QPushButton::clicked, this, [this]() {
        bool ok = colorTuner_->saveThresholds(QStringLiteral("colors.yml"));
        statusBar()->showMessage(ok ? QStringLiteral("颜色阈值已保存到 colors.yml")
                                    : QStringLiteral("保存失败"), 3000);
    });
    connect(btnSaveAs_, &QPushButton::clicked, this, [this]() {
        QString path = QFileDialog::getSaveFileName(
            this, QStringLiteral("另存颜色阈值"), QStringLiteral("colors.yml"),
            QStringLiteral("颜色阈值 (*.yml *.yaml)"));
        if (path.isEmpty()) return;
        bool ok = colorTuner_->saveThresholds(path);
        statusBar()->showMessage(ok ? QStringLiteral("已另存：%1").arg(path)
                                    : QStringLiteral("另存失败"), 3000);
    });
    connect(btnLoad_, &QPushButton::clicked, this, [this]() {
        QString path = QFileDialog::getOpenFileName(
            this, QStringLiteral("加载颜色阈值"), QStringLiteral("colors.yml"),
            QStringLiteral("颜色阈值 (*.yml *.yaml)"));
        if (path.isEmpty()) return;
        bool ok = colorTuner_->loadThresholds(path);
        statusBar()->showMessage(ok ? QStringLiteral("已加载：%1").arg(path)
                                    : QStringLiteral("加载失败（文件格式不符？）"), 3000);
    });

    // 启动时自动读回上次保存的颜色阈值，免得每次重采
    if (QFile::exists(QStringLiteral("colors.yml")) &&
        colorTuner_->loadThresholds(QStringLiteral("colors.yml"))) {
        statusBar()->showMessage(QStringLiteral("已自动加载 colors.yml"), 3000);
    }
}

// ═══════════════════════════════════════════════════════════════
//  相机控制
// ═══════════════════════════════════════════════════════════════
void MainWindow::onOpenDevice() {
    if (!camera_) return;
    if (camera_->open()) {
        deviceOpened_ = true;
        // 把相机检测到的 Bayer 格式注入视觉引擎，让其兜底 demosaic() 与主路径一致。
        int code = camera_->getInfo().bayerPattern;
        if (code != 0) {
            VisionEngine::Config vcfg = visionEngine_.config();
            vcfg.bayerPattern = code;
            visionEngine_.initialize(vcfg);
        }
        statusBar()->showMessage(QStringLiteral("设备已打开"), 2000);
    }
}

void MainWindow::onCloseDevice() {
    if (grabTimer_) grabTimer_->stop();
    if (camera_) camera_->close();
    deviceOpened_ = false;
    statusBar()->showMessage(QStringLiteral("设备已关闭"), 2000);
}

void MainWindow::onStartGrab() {
    if (!camera_ || !camera_->isOpen()) { onOpenDevice(); }
    if (camera_ && camera_->isOpen()) {
        captureCount_ = 0; processCount_ = 0; lostFrameCount_ = 0;
        rateWindowStart_ = std::chrono::steady_clock::now();
        grabTimer_->start();
        statusBar()->showMessage(QStringLiteral("实时显示已开始 (25Hz)"), 2000);
    }
}

void MainWindow::onStopGrab() {
    grabTimer_->stop();
    postStop(1);
    // 对应老版本 m_LostFrame=0：停止实时显示时清零帧数统计
    captureCount_ = 0; processCount_ = 0; lostFrameCount_ = 0;
    editCapRate_->setText(QStringLiteral("0"));
    editProcRate_->setText(QStringLiteral("0"));
    editLostFrame_->setText(QStringLiteral("0"));
    statusBar()->showMessage(QStringLiteral("实时显示已停止"), 2000);
}

void MainWindow::onSoftTrigger() {
    if (!camera_ || !camera_->isOpen()) return;
    cv::Mat frame;
    try {
        if (camera_->grab(frame) && !frame.empty()) {
            runPipeline(frame);
        }
    } catch (const cv::Exception& e) {
        LOGE("UI", "cv::Exception in onSoftTrigger: %s", e.what());
    } catch (const std::exception& e) {
        LOGE("UI", "std::exception in onSoftTrigger: %s", e.what());
    }
}

void MainWindow::onGrabTick() {
    if (!camera_) return;
    // ── 保险·相机断线自动重连(2026-07-19): 断流后 grab 永不自愈(实锤 status=-14
    // 连刷28017次), 且车会一直执行最后一条轮速指令跑瞎。三段状态机:
    // ①断流0.5s → 全车急停一次; ②断流2s → close+open 重连; ③失败每5s重试。──
    // 断流保护改墙钟(2026-07-27 解除帧率上限): tick 从固定40ms改5ms(相机节拍驱动),
    // "N帧=N×40ms"的帧数阈值失义, 全部换 QElapsedTimer 毫秒判定(0.5s急停/2s重连/5s重试)。
    // 长曝光(如40ms)下 grab 20ms超时会周期性空手而归——那是"等下一帧", 非断流;
    // 墙钟判定天然容忍(失败流要连续满0.5s才算断流, 有帧到就复位)。
    static QElapsedTimer failClock;      // 首次取帧失败起表; 成功即失效
    static QElapsedTimer reopenClock;    // 重连冷却起表
    if (!camera_->isOpen()) {
        if (camReconnecting_ &&
            (!reopenClock.isValid() || reopenClock.elapsed() >= reopenCooldown_)) {
            if (camera_->open()) {
                camReconnecting_ = false;
                grabFailStreak_ = 0;
                blindStopSent_ = false;
                failClock.invalidate();
                LOGI("HAL", "相机自动重连成功, 恢复采集");
                statusBar()->showMessage(QStringLiteral("相机自动重连成功"), 3000);
            } else {
                reopenCooldown_ = 5000;   // 5s 后再试(重连尝试本身有开销, 不能每拍砸)
                reopenClock.restart();
                LOGE("HAL", "相机自动重连失败, 5秒后重试");
            }
        }
        return;
    }
    // ── 视觉流水线收割+预取(2026-07-27 真流水线): 帧N在工作线程算的同时, UI 抓取+
    // 预处理帧N+1 存预取槽; N一算完→策略/发车, 并立刻提交N+1=无缝衔接。环时从
    // "grab+prep+vision 串行和(~11ms)"降到 max(vision, 相机帧period)(~7.7ms@130fps)。──
    if (visBusy_) {
        const cv::Mat visBgrDone = visBgr_;   // 收割前锁定在途帧的bgr(提交预取会覆写)
        if (visFut_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            bool ok = false;
            VisionResult v;
            try {
                v = visFut_.get();
                ok = true;
            } catch (const std::exception& e) {
                lostFrameCount_++;
                LOGE("UI", "视觉工作线程异常: %s", e.what());
            }
            visBusy_ = false;
            if (preFetched_) {            // 立刻续上预取帧 → 视觉零空转
                submitVision(preRaw_, preBgr_, preCaptureMs_);
                preFetched_ = false;
            }
            if (ok) finishVision(v, visBgrDone);
            if (visBusy_) return;         // 已续上新任务: 本拍到此(下一拍去预取)
            // 没有预取帧(启动/断流后): 落到下方常规 抓帧→提交
        } else {
            // 视觉还在算: 抓取+预处理下一帧入预取槽(与视觉计算重叠)
            if (!preFetched_) {
                cv::Mat preRaw;
                QElapsedTimer pg; pg.start();
                if (camera_->grab(preRaw) && !preRaw.empty()) {
                    if (grabFailStreak_ > 0) { grabFailStreak_ = 0; blindStopSent_ = false; }
                    perfGrabMs_ = pg.nsecsElapsed() / 1e6;
                    runPipeline(preRaw);   // 拜耳+显示+存入预取槽(visBusy_下不提交)
                }
            }
            return;
        }
    }
    cv::Mat raw;
    try {
        // ── 控制环秒表(2026-07-17; 2026-07-27 修读数: 只在真拿到帧时重启——此前每次
        // 尝试都重启, 低速相机(长曝光)下 grab 常空手, "处理fps"显示的是尝试间隔而非
        // 真帧间隔, 虚高到30-40(实际相机才10fps), 用户实锤"曝光100000处理还40"揭穿) ──
        static QElapsedTimer loopT;
        QElapsedTimer stgT; stgT.start();
        if (!camera_->grab(raw) || raw.empty()) {
            lostFrameCount_++;
            ++grabFailStreak_;
            if (!failClock.isValid()) failClock.start();
            if (failClock.elapsed() >= 500 && !blindStopSent_) {
                // 断流0.5s: 全车急停(车此刻仍在执行断流前最后一条轮速指令)
                blindStopSent_ = true;
                postStop(1);
                LOGE("HAL", "相机断流0.5s: 已发全车急停(防瞎跑), 2秒内未恢复将自动重连");
                statusBar()->showMessage(QStringLiteral("⚠ 相机断流：已急停全车"), 5000);
            }
            if (failClock.elapsed() >= 2000) {
                // 断流2s: 判定不可自愈, 进入重连状态机
                LOGW("HAL", "相机断流%.1fs(连续%d次取帧失败), close后尝试自动重连",
                     failClock.elapsed() / 1000.0, grabFailStreak_);
                camera_->close();
                camReconnecting_ = true;
                reopenCooldown_ = 1000;   // 1s 后首次重开(给SDK/USB栈一点喘息)
                reopenClock.restart();
                failClock.invalidate();
            }
            return;
        }
        if (grabFailStreak_ > 0) { grabFailStreak_ = 0; blindStopSent_ = false; failClock.invalidate(); }
        const double loopMs = loopT.isValid() ? loopT.restart() : 0.0;   // 真帧间隔
        if (!loopT.isValid()) loopT.start();
        perfGrabMs_ = stgT.nsecsElapsed() / 1e6;
        perfLoopMs_ = loopMs;
        runPipeline(raw);
    } catch (const cv::Exception& e) {
        lostFrameCount_++;
        LOGE("UI", "cv::Exception in onGrabTick: %s", e.what());
    } catch (const std::exception& e) {
        lostFrameCount_++;
        LOGE("UI", "std::exception in onGrabTick: %s", e.what());
    }
}

void MainWindow::submitVision(const cv::Mat& raw, const cv::Mat& bgr, qint64 captureMs) {
    // Mat按值捕获=引用计数持有底层缓冲, 工作线程只读; visBusy_ 串行化在途任务。
    visBgr_ = bgr;
    visBusy_ = true;
    visFut_ = std::async(std::launch::async, [this, raw, bgr, captureMs]() {
        const auto w0 = std::chrono::steady_clock::now();
        VisionResult v = visionEngine_.process(raw, bgr);
        v.hostCaptureUtcMs = captureMs;
        perfVisMs_ = std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - w0).count();
        return v;
    });
}

void MainWindow::runPipeline(const cv::Mat& frame) {
    // 所有成功取帧路径（普通、预取、软触发）统一计数，避免预取漏计。
    ++captureCount_;
    const qint64 captureMs = QDateTime::currentMSecsSinceEpoch();
    // 统一转一次 BGR：视觉引擎、主画面视频、颜色页放大区共用，
    // 避免各自重复 demosaic
    cv::Mat bgr;
    QElapsedTimer stgT; stgT.start();
    try {
    if (frame.channels() == 3) {
        bgr = frame;
    } else {
        // 解码顺序：界面手选(bayerOverride_) > 相机检测 > 回退 BayerBG。
        // 手编码若与真机不符会 R↔B 互换 → 黄(R+G)被解码成蓝/青。
        // 本机大恒相机实测为 BGGR 排列，故回退默认用 BayerBG2BGR。
        int code = bayerOverride_;
        if (code == 0 && camera_) code = camera_->getInfo().bayerPattern;
        cv::cvtColor(frame, bgr, code != 0 ? code : cv::COLOR_BayerBG2BGR);
    }

    // 存当前帧(标定样本): QImage::save 写盘(零新依赖, 链接的OpenCV无imgcodecs;
    // Qt 路径处理天然унicode安全)
    if (saveFrameRequested_ && !bgr.empty()) {
        saveFrameRequested_ = false;
        QImage img(bgr.data, bgr.cols, bgr.rows,
                   static_cast<int>(bgr.step), QImage::Format_BGR888);
        QString dir = QCoreApplication::applicationDirPath() + "/../../calib_data";
        if (!QDir(dir).exists()) dir = QCoreApplication::applicationDirPath();
        QString fn = dir + "/frame_" +
                     QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss") + ".png";
        if (img.copy().save(fn, "PNG")) {
            LOGI("UI", "当前帧已存: %s (%dx%d)", fn.toUtf8().constData(),
                 bgr.cols, bgr.rows);
            statusBar()->showMessage(QStringLiteral("画面已存: %1").arg(fn), 4000);
        } else {
            statusBar()->showMessage(QStringLiteral("存帧失败: %1").arg(fn), 4000);
        }
    }

    // ── 一键自动标定: 抓单帧(状态1), 存盘后进哨兵态(状态2, 见视觉结果处) ──
    if (autoCalibState_ == 1 && !bgr.empty()) {
        QImage img(bgr.data, bgr.cols, bgr.rows,
                   static_cast<int>(bgr.step), QImage::Format_BGR888);
        const QString fn = calibDataDir() + "/frame_auto_" +
                           QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss") + ".png";
        if (!img.copy().save(fn, "PNG")) {
            autoCalibState_ = 0;
            autoCalibFrames_.clear();
            calibWidget_->setAutoCalibRunning(false);
            calibWidget_->setAutoCalibStatus(QStringLiteral("中止: 抓帧写盘失败"));
            statusBar()->showMessage(QStringLiteral("自动标定中止: 抓帧写盘失败 %1").arg(fn), 6000);
        } else {
            LOGI("UI", "一键自动标定: 空场帧已存 %s", fn.toUtf8().constData());
            autoCalibFrames_ << fn;
            autoCalibState_ = 2;   // 同帧视觉结果做空场哨兵, 放行即起脚本
        }
    }

    const double bayerMs = stgT.nsecsElapsed() / 1e6; stgT.restart();
    // ── 先显示画面，再做视觉 ──
    // 显示必须独立于视觉：下面的 resize/process/读号哪怕抛异常被 catch 跳帧，
    // 图像也已经刷新出来了，不会出现"点了开始却一直不加载"。
    checkCalibSignature(bgr);   // 标定失配自检(每100帧一测, ~400点采样, <0.1ms)
    // 比赛显示降频(2026-07-24 提速: 显示占4ms/环)——比赛中隔帧刷新, 肉眼无感
    // (12.5fps 显示), 省约2ms/环; 非比赛(调试/采色/归位)保持逐帧。
    static unsigned dispSkip = 0;
    static QElapsedTimer dispClock;
    bool showNow;
    if (fastLoop_) {
        // 高速环: 显示按墙钟限频30fps(肉眼上限), 100Hz级环不再为重绘买单
        if (!dispClock.isValid()) { dispClock.start(); showNow = true; }
        else if (dispClock.elapsed() >= 33) { dispClock.restart(); showNow = true; }
        else showNow = false;
    } else {
        showNow = !(isRunning_ && ((++dispSkip) & 1u));
    }
    if (showNow) {
        fieldView_->setFrame(bgr);
        if (tabWidget_->currentWidget() == colorTuner_) {
            colorTuner_->setFrame(bgr);
        }
    }
    const double showMs = stgT.nsecsElapsed() / 1e6; stgT.restart();
    perfBayerMs_ = bayerMs; perfShowMs_ = showMs;

    // ── 视觉(2026-07-27): fastLoop=1 流水线化——全分辨率处理抛工作线程, 本函数返回后
    // UI 继续跑, 下一拍抓帧N+1与处理帧N重叠(Mat按值捕获=引用计数, 工作线程只读;
    // visBusy_ 串行化在途任务)。默认(fastLoop=0)=同步处理+立即 finishVision, 行为
    // 与提速改造前逐拍一致(40ms环/策略25Hz)。──
    if (fastLoop_) {
        if (visBusy_) {
            // 视觉正忙: 本帧已完成 拜耳/显示 预处理 → 存预取槽, 视觉一收割立刻提交
            preRaw_ = frame; preBgr_ = bgr; preFetched_ = true;
            preCaptureMs_ = captureMs;
        } else {
            submitVision(frame, bgr, captureMs);
        }
    } else {
        const auto w0 = std::chrono::steady_clock::now();
        VisionResult v = visionEngine_.process(frame, bgr);
        v.hostCaptureUtcMs = captureMs;
        // A bounded diagnostic capture, before overlays, paired with live thresholds.
        // Only while stopped and sampling: never add PNG I/O to match control timing.
        if (post1442Vision_ && !isRunning_ && !isHoming_ && tabWidget_->currentWidget() == colorTuner_ &&
            v.numOurRobots == 0 && !bgr.empty()) {
            static QElapsedTimer captureClock;
            static int captures = 0;
            if (captures < 6 && (!captureClock.isValid() || captureClock.elapsed() >= 10000)) {
                captureClock.start();
                ++captures;
                const QString dir = QCoreApplication::applicationDirPath() + "/vision_diagnostics";
                QDir().mkpath(dir);
                const QString stem = dir + "/lost_" + QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss_zzz");
                QImage raw(bgr.data, bgr.cols, bgr.rows, static_cast<int>(bgr.step), QImage::Format_BGR888);
                const bool frameSaved = raw.save(stem + ".png", "PNG");
                const bool colorsSaved = colorTuner_->saveThresholds(stem + "_colors.yml");
                LOGI("VISION", "Loss diagnostic: blobs=%d cars=%d dense=%d raw=%d colors=%d path=%s",
                     v.numTeamBlobs, v.numOurRobots, v.visionDenseScan, frameSaved, colorsSaved,
                     stem.toUtf8().constData());
            }
        }
        perfVisMs_ = std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - w0).count();
        finishVision(v, bgr);
    }
    return;
    } catch (const cv::Exception& e) {
        lostFrameCount_++;
        LOGE("UI", "cv::Exception in runPipeline(采集/显示段): %s", e.what());
    } catch (const std::exception& e) {
        lostFrameCount_++;
        LOGE("UI", "std::exception in runPipeline(采集/显示段): %s", e.what());
    }
}

void MainWindow::finishVision(const VisionResult& vision, const cv::Mat& bgr) {
    try {
    if (isRunning_ && std13Active_) writeVisionAudit(vision, bgr);
    // 处理帧率权威计时(2026-07-27): 以"帧完成间隔"为准——预取流水线下 onGrabTick 的
    // 主路径grab不再逐帧走, 旧计时点会失真。
    {
        static QElapsedTimer frameClock;
        perfLoopMs_ = frameClock.isValid() ? frameClock.restart() : 0.0;
        if (!frameClock.isValid()) frameClock.start();
    }
    // 处理率计数(2026-07-27 修显示口径: 曾在函数尾=策略门之后, 只数策略帧(~22)与
    // 右下角视觉环(~140)对不上。挪到门前=每个处理完的视觉帧都计, 两处读数一致)。
    processCount_++;
    {
        auto nowRt = std::chrono::steady_clock::now();
        auto msRt = std::chrono::duration_cast<std::chrono::milliseconds>(nowRt - rateWindowStart_).count();
        if (msRt >= 1000) {
            editCapRate_->setText(QString::number(captureCount_ * 1000.0 / msRt, 'f', 1));
            editProcRate_->setText(QString::number(processCount_ * 1000.0 / msRt, 'f', 1));
            editLostFrame_->setText(QString::number(lostFrameCount_));
            captureCount_ = 0; processCount_ = 0;
            rateWindowStart_ = nowRt;
        }
    }
    lastVision_ = vision;   // 视差一键校准等交互功能取最近车位用
    const double bayerMs = perfBayerMs_, showMs = perfShowMs_, visMs = perfVisMs_;
    (void)bayerMs; (void)showMs; (void)visMs;

    // ── 一键自动标定·抓帧后双预检(先清状态再弹窗——弹窗事件循环里 grabTimer
    // 会继续跑本函数, 状态已离开 2 不会重入): ──
    // ① 亮度: 欠曝帧白线没对比度, 检测必败——直接指路调曝光, 不让用户对着
    //    "检测失败"猜原因。判据用 P99 灰度当"白线亮度"代理: MiroSot 黑场白线,
    //    全图均值天然低(实测正常帧仅 37), 均值阈值会误拦好帧; P99 分离度足
    //    (正常帧 103 / 真机欠曝失败帧 32, 阈值 60)。过亮才看均值(黑场糊白)。
    // ② 空场哨兵只看场内(真机实锤修正: 拿出场地放在镜头视野内的车曾被误拦)
    //    ——用世界坐标判定: 烘焙表把墙外像素钳到场界, 场外目标恰落边界,
    //    3cm 内缩即排除。无标定时世界坐标=像素直通, 判定自然退化为几乎不拦,
    //    属可接受弱化(全新系统本就没有可误拦的跟踪)。
    if (autoCalibState_ == 2) {
        cv::Mat grayPre;
        cv::cvtColor(bgr, grayPre, cv::COLOR_BGR2GRAY);
        const double meanGray = cv::mean(grayPre)[0];
        int histPre[256] = {};
        long long nSamp = 0;
        for (int r = 0; r < grayPre.rows; r += 2) {      // 隔行隔列采样, 统计足够
            const uchar* row = grayPre.ptr<uchar>(r);
            for (int c = 0; c < grayPre.cols; c += 2) { ++histPre[row[c]]; ++nSamp; }
        }
        int p99 = 255;
        for (long long cum = 0; p99 > 0; --p99) {
            cum += histPre[p99];
            if (cum >= nSamp / 100) break;               // 自上而下累计到 1%
        }
        auto inField = [](double x, double y) {
            return x > 3.0 && x < 217.0 && y > 3.0 && y < 177.0;
        };
        int nIn = 0;
        for (int i = 0; i < vision.numOurRobots; ++i)
            if (inField(vision.ourRobots[i].x, vision.ourRobots[i].y)) ++nIn;
        for (int i = 0; i < vision.numOpponentsRaw; ++i)
            if (inField(vision.opponentsRawWorld[i].x, vision.opponentsRawWorld[i].y)) ++nIn;
        if (vision.ballVisible && inField(vision.ball.x, vision.ball.y)) ++nIn;

        const bool dark = p99 < 60;
        const bool bright = meanGray > 170.0;
        if (dark || bright) {
            autoCalibState_ = 0;
            autoCalibFrames_.clear();
            LOGW("UI", "一键自动标定: 亮度预检中止(白线亮度P99=%d, 全图均值%.0f, %s)",
                 p99, meanGray, dark ? "过暗" : "过亮");
            calibWidget_->setAutoCalibRunning(false);
            calibWidget_->setAutoCalibStatus(
                dark ? QStringLiteral("已中止: 画面过暗(白线亮度%1, 需≥60), 先调大曝光/增益").arg(p99)
                     : QStringLiteral("已中止: 画面过亮(均值%1), 先调小曝光/增益")
                           .arg(meanGray, 0, 'f', 0));
            QMessageBox::warning(this, QStringLiteral("自动标定已中止: 画面亮度不合适"),
                (dark ? QStringLiteral("画面过暗: 白线亮部只有 %1(建议 ≥60)。\n\n"
                                       "请在相机页「基本参数设置」调大「曝光」或「增益」,\n"
                                       "画面里白线清晰可辨后重试。\n"
                                       "(标定只看亮度对比度, 白平衡/颜色不影响)").arg(p99)
                      : QStringLiteral("画面过亮(全图均值 %1), 黑场地都泛白了。\n\n"
                                       "请在相机页「基本参数设置」调小「曝光」或「增益」后重试。")
                            .arg(meanGray, 0, 'f', 0)));
        } else {
            // 空场哨兵(2026-09-22 取消拦截): 车色标/橙球按饱和度剔除, 线由数百点拟合、角点取交点,
            // 仿真车压角点/中线/底边时与空场标定最大差 0.6cm, 直接带车标定, 仅记日志
            if (nIn > 0)
                LOGI("UI", "一键自动标定: 场内检出%d个目标, 带车标定", nIn);
            autoCalibState_ = 4;
            launchAutoCalibScript();
        }
    }
    // ── 秒表汇总: 每50帧LOGI一次+刷状态栏(策略段极轻, 并入余量) ──
    {
        static double aL=0, aG=0, aB=0, aS=0, aV=0; static int pn=0;
        aL += perfLoopMs_; aG += perfGrabMs_; aB += bayerMs; aS += showMs; aV += visMs;
        if (++pn >= 50) {
            // 相机实际输出帧率(与处理帧率是两个概念: 相机吐多快 vs 我们处理多快)
            double camFps = -1;
#ifdef FIRA_HAS_DAHENG
            if (auto* dc = dynamic_cast<hal::DahengCamera*>(camera_.get())) camFps = dc->currentFps();
#endif
            LOGI("PERF", "相机%.0ffps | 处理%.0fms(≈%.1ffps) | 采集%.0f 拜耳%.0f 显示%.0f 视觉%.0f 策略%.1f 控制%.1f 发%.0f ms",
                 camFps, aL/pn, 1000.0/std::max(1.0, aL/pn), aG/pn, aB/pn, aS/pn, aV/pn,
                 perfStratMs_, perfCtrlMs_, perfSendMs_.load());
            if (fpsLabel_)
                fpsLabel_->setText(QStringLiteral("相机%1 | 处理%2fps | 采%3 拜%4 显%5 视%6 发%7ms")
                    .arg(camFps > 0 ? QString::number(camFps, 'f', 0) : QStringLiteral("--"))
                    .arg(1000.0/std::max(1.0, aL/pn), 0, 'f', 1).arg(aG/pn, 0, 'f', 0)
                    .arg(aB/pn, 0, 'f', 0).arg(aS/pn, 0, 'f', 0).arg(aV/pn, 0, 'f', 0)
                    .arg(perfSendMs_.load(), 0, 'f', 0));
            aL=aG=aB=aS=aV=0; pn=0;
        }
    }

    // 采色成功自动保存：阈值改动后(autoSaveArmed_)一旦识别满 5 车，自动把当前
    // 阈值固化到 colors.yml，并解除武装——只在"武装→满 5 车"的那一刻写一次，
    // 之后持续满 5 车也不再重复写盘。再次调阈值会重新武装。
    if (autoSaveArmed_ && vision.numOurRobots == 5) {
        autoSaveArmed_ = false;
        bool ok = colorTuner_->saveThresholds(QStringLiteral("colors.yml"));
        statusBar()->showMessage(
            ok ? QStringLiteral("已识别到 5 车，颜色阈值自动保存到 colors.yml")
               : QStringLiteral("识别到 5 车，但自动保存失败"), 3000);
    }

    // 比赛与归位互斥：isRunning_ 走完整决策 step()，isHoming_ 走归位控制环 home()。
    // (压零环已按用户要求移除(2026-07-21): 与手动遥控/静摩擦测试互相干扰。
    //  停车依赖: 停止比赛三连发急停 + 桥接退出压零 + 相机断流急停 三层;
    //  残余风险=停止时三发全丢包(概率极低), 兜底手段是拔发射器电。)
    // 手动遥控·连续发(2026-07-25): 手动改走比赛/归位同一条【每视觉帧】连续发送路径,
    // 与它们同节奏、零空档。此前手动用 100ms 定时器留空档→电机断电→车3左轮起步摩擦
    // 大、重启慢半拍累积成前进左偏(usb340工具连续发所以直, 用户实锤"右轮比左轮快")。
    // 全链路原始等速、无任何 trim/补偿。手动按住任一车=独占, 自动环路让路; 松开恢复。
    // ── 策略节拍 = 每视觉帧(2026-07-27 用户实锤"原版策略不是25Hz"): 原版(陈旭东)
    // GrabThreadProc 就是相机多快策略多快, 逐帧步进; 球速cm/帧、帧计时器全是逐帧
    // 语义, 任意帧率下自洽(原版在相机全速下验证过)。曾按40ms墙钟锁25Hz(移植节拍),
    // 已按用户令解锁。金标不受影响(仿真按自己的步进调 step)。
    // 注: 我方新增的帧数迟滞(角色去抖/zone滞回/名额帽hold等)在高帧率下墙钟时长
    // 等比缩短——若真机角色震荡回升, 把那些常数按 fps/25 放大即可(诊断会显示次/秒)。
    // ── 策略节拍回 25Hz(2026-07-27 终局, 用户实锤"130Hz策略效果不如25帧版") ──
    // STEPPERF证明 step 仅0.02ms——问题不在耗时, 在语义: 角色去抖/名额帽/迟滞全按
    // 25Hz调教, 130Hz下墙钟缩短5倍行为变毛躁; 录制(遥测/PNG每10策略帧)也被130Hz
    // 放大成风暴。故: 视觉/显示保持全速(100-130fps, 感知新鲜), 策略/发车/录制回
    // 40ms墙钟=与验证过的比赛行为逐位一致。vision_tune.ini strategyHz 可调(实验用)。
    static QElapsedTimer stratClock;
    static int stratPeriodMs = -1;
    if (stratPeriodMs < 0) {
        stratPeriodMs = 1000 / strategyHz_;
        LOGI("UI", "策略节拍: %dHz(周期%dms, 帧常数倍率%.2f)%s", strategyHz_, stratPeriodMs,
             strategyHz_ / 25.0, strategyHz_ == 25 ? "(验证基线)" : "(实验档)");
    }
    bool stratTick = true;
    // 归位环固定40ms(2026-07-27 真机实锤: 90Hz下到位车对视觉角度噪声逐帧修正=原地扭,
    // 归位是站桩定位不需要高频反应; 比赛节拍不受此影响)
    const int effPeriodMs = isHoming_ ? 40 : stratPeriodMs;
    if (fastLoop_) {
        // 累加器节拍(2026-07-27 修: restart式每拍多欠半个视觉帧间隔→实测22Hz而非25;
        // 累加器长期平均严格踏准 stratPeriodMs, 落后>200ms则重锚防追赶连发)。
        static qint64 stratNextMs = -1;
        if (!stratClock.isValid()) { stratClock.start(); stratNextMs = stratPeriodMs; }
        else {
            const qint64 nowMs = stratClock.elapsed();
            if (nowMs < stratNextMs) stratTick = false;
            else {
                stratNextMs += effPeriodMs;
                if (nowMs - stratNextMs > 200) stratNextMs = nowMs + effPeriodMs;
            }
        }
    }
    if (!stratTick) return;   // 非策略拍: 本帧只做了显示/感知, 控制段跳过

    // 叠加setter限频: 纯显示, 30fps封顶零损失
    static QElapsedTimer ovSetClock;
    bool ovSet = true;
    if (fastLoop_) {
        if (!ovSetClock.isValid()) ovSetClock.start();
        else if (ovSetClock.elapsed() < 33) ovSet = false;
        else ovSetClock.restart();
    }
    // 控制段秒表(策略step单独计时)
    QElapsedTimer ctlT; ctlT.start();
    const int manualRobot = gameControl_ ? gameControl_->manualActiveRobot() : -1;
    if (manualRobot >= 0) {
        if (transmitter_ && transmitter_->isConnected()) {
            WheelVelocity c5[5] = {};
            if (manualRobot < 5)
                c5[manualRobot] = WheelVelocity(
                    static_cast<double>(gameControl_->manualLeft()),
                    static_cast<double>(gameControl_->manualRight()));
            postSend(c5);   // 原始等速, 无补偿(经发送线程, HID阻塞不占环)
        }
        // 手动态清诊断叠加, 防上一局角色/箭头残留
        if (ovSet) {
        fieldView_->setWheelCommands({}, {}, false);
        fieldView_->setRoles({}, false);
        fieldView_->setTargets({}, false, true);
        fieldView_->setZoneInfo(0, false);
        fieldView_->setOppArchetype(QString(), false);
        }
    } else if (isRunning_ || isHoming_) {
        std::array<WheelVelocity, 12> cmds{};
        QElapsedTimer stpT; stpT.start();
        if (isRunning_ && std13Active_) {
            std13Runner_.step(vision, cmds);
            if(tuningTrials_){int id=std13Panel_->params().robotNo;tuningTrials_->recordControl(QDateTime::currentMSecsSinceEpoch(),std13Runner_.status(),cmds[id].left,cmds[id].right,std13Runner_.diagnostics(),std13Runner_.diagnosticReason());}
            if (ovSet) std13Panel_->showStatus(std13Runner_.status(), true);
        }
        else if (isRunning_) strategyEngine_.step(vision, cmds);
        else if (std13Active_) {
            std13Runner_.home(vision, cmds);
            if (ovSet) std13Panel_->showStatus(std13Runner_.status(), true);
        }
        else            strategyEngine_.home(vision, cmds);
        perfStratMs_ = stpT.nsecsElapsed() / 1e6;
        if (auditFile_ && isRunning_ && std13Active_) {
            QJsonObject event;
            event["event"] = "control";
            event["capture_utc_ms"] = double(vision.hostCaptureUtcMs);
            event["command_utc_ms"] = double(QDateTime::currentMSecsSinceEpoch());
            event["vision_monotonic_s"] = vision.timestamp;
            event["circled"] = std13Runner_.status().circled;
            event["shooting"] = std13Runner_.status().shooting;
            event["control_reason"]=QString::fromStdString(std13Runner_.diagnosticReason());
            QJsonObject detail;
            for(const auto& entry:std13Runner_.diagnostics()) detail[QString::fromStdString(entry.first)]=entry.second;
            event["control_detail"]=detail;
            event["robot_seen"]=std13Runner_.status().robotSeen;
            event["ball_seen"]=std13Runner_.status().ballSeen;
            event["transport_connected"] = transmitter_ && transmitter_->isConnected();
            QJsonArray wheels;
            for (int i=1;i<=5;++i) {
                QJsonObject w; w["robot"]=i; w["left"]=cmds[i].left; w["right"]=cmds[i].right;
                wheels.append(w);
            }
            event["wheels"] = wheels;
            auditFile_->write(QJsonDocument(event).toJson(QJsonDocument::Compact)+"\n");
        }
        if (transmitter_ && transmitter_->isConnected()) {
            WheelVelocity c5[5];
            for (int i = 0; i < 5; ++i) c5[i] = cmds[i + 1];
            if(isRunning_ && std13Active_ && tuningTrials_){
                for(const auto& wheel:c5)if(std::abs(wheel.left)>0.01 || std::abs(wheel.right)>0.01){tuningTrials_->markDeparture(QDateTime::currentMSecsSinceEpoch());break;}
            }
            // 【用户令 2026-07-25】比赛/归位也删除 0.95 轮差补偿, 一律发原始指令——
            // 不靠软件补偿掩盖 #3 前进走弧(另查真因)。原 applyWheelTrim(c5) 已移除,
            // wheel_trim.ini 不再生效; 全链路(手动+比赛+归位)现在都是原始等速。
            postSend(c5);   // 经发送线程: HID ~20ms 阻塞不再吃掉环时(131Hz元凶)
        } else {
            // ★此前静默丢指令——比赛/归位跑着但发射器断连, 车自然"没反应"。
            // 每秒告警一次(25帧), 进诊断页问题卡片。
            static int txWarnTick = 0;
            if (++txWarnTick >= 25) {
                txWarnTick = 0;
                LOGW("HAL", "发射器未连接, 指令未发送——车不会动(检查USB340/桥接进程/重启软件)");
            }
        }
        // 视觉健康告警(每秒): 识别不足时未识别车不下发指令, 现象同样是"车没反应"
        static int visWarnTick = 0;
        if (++visWarnTick >= 25) {
            visWarnTick = 0;
            if (vision.numOurRobots < 5) {
                bool seen[6] = {};
                for (int i = 0; i < vision.numOurRobots; ++i) {
                    int id = vision.robotIDs[i];
                    if (id >= 0 && id < 5) seen[id + 1] = true;
                }
                QString miss;
                for (int c = 1; c <= 5; ++c) if (!seen[c]) miss += QString::number(c) + QStringLiteral("号 ");
                LOGW("VISION", "只识别到 %d/5 台我方车, 缺: %s——未识别的车不动(检查该车采色/车号色点/光照)",
                     vision.numOurRobots, miss.toUtf8().constData());
            }
            if (!vision.ballVisible)
                LOGW("VISION", "球未识别——决策沿用上一帧球位(检查球色采样)");
            if (isRunning_ && vision.numOpponentsRaw == 0)
                LOGW("VISION", "未识别到任何对手——避障/世界模型都看不见对面"
                     "(OPP 未采色? 或色块面积/边长超出检测门限)");
        }
        // 比赛数据输出: 只录真决策帧(step), 归位控制环不算比赛数据
        if (isRunning_ && dataRecorder_.isRecording()) {
            // 感知层常开(2026-07-17): arch元数据不再受世界模型开关门控——
            // 此前恒-1, 真机对打的对手原型感知白瞎了一场
            dataRecorder_.setFrameMeta(
                strategyEngine_.carRoles(),
                (int)strategyEngine_.opponentEstimate().archetype,
                strategyEngine_.counterThreat());
            dataRecorder_.recordFrame(vision, cmds);
        }
        // (对手原型状态栏显示已删——2026-07-27 用户令: 分类器已判死(对谁都判"均衡"),
        //  挂着误导。感知数据仍进遥测供离线诊断。)
        // 调试叠加(ovSet 30fps限频, 纯显示): 轮速/角色/目标/区号/原型
        if (ovSet) {
        std::array<double, 6> cl{}, cr{};
        for (int i = 1; i <= 5; ++i) { cl[i] = cmds[i].left; cr[i] = cmds[i].right; }
        fieldView_->setWheelCommands(cl, cr, true);
        // 角色分配叠加：仅比赛(step)时有意义，归位(home)不显示角色
        if (isRunning_) fieldView_->setRoles(strategyEngine_.carRoles(), true);
        else            fieldView_->setRoles({}, false);
        // B诊断叠加·目标箭头/区号/对手原型(task#18). carTargets 是引擎信念系→反变换回 vision系.
        if (isRunning_) {
            const bool leftHalf = (strategyEngine_.fieldHalf() == 0);
            auto eng = strategyEngine_.carTargets();
            std::array<Vec2, 6> tv{};
            for (int c = 1; c <= 5; ++c) {
                if (leftHalf) tv[c] = { eng[c].x, 180.0 - eng[c].y };   // 逆Y翻转
                else          tv[c] = { 220.0 - eng[c].x, eng[c].y };   // 逆右半场镜像
            }
            fieldView_->setTargets(tv, true, leftHalf);
            fieldView_->setZoneInfo(strategyEngine_.currentZone(), true);
            fieldView_->setOppArchetype(QString(), false);   // 原型标注已弃(分类器无信号)
        } else {
            fieldView_->setTargets({}, false, true);
            fieldView_->setZoneInfo(0, false);
            fieldView_->setOppArchetype(QString(), false);
        }
        }
        // A逐帧遥测(纯观测): 每帧一行 JSON(不限频, 诊断完整性优先; 挂录制复选框)
        if (isRunning_ && dataRecorder_.isRecording()) writeTelemetry(vision, cmds);
    } else {
        if (ovSet) {
        fieldView_->setWheelCommands({}, {}, false);
        fieldView_->setRoles({}, false);
        fieldView_->setTargets({}, false, true);
        fieldView_->setZoneInfo(0, false);
        fieldView_->setOppArchetype(QString(), false);
        }
    }
    perfCtrlMs_ = ctlT.nsecsElapsed() / 1e6;   // 控制段总时长(策略+发投递+叠加)
    // 叠加重绘限频(2026-07-27): frameProcessed→FieldView updateOverlay 全量重绘,
    // 高速环下每帧画=隐形大户; 墙钟30fps封顶(常规环 25fps 本就低于此, 恒放行)。
    {
        static QElapsedTimer ovClock;
        bool ovNow = true;
        if (fastLoop_) {
            if (!ovClock.isValid()) ovClock.start();
            else if (ovClock.elapsed() < 33) ovNow = false;
            else ovClock.restart();
        }
        if (ovNow) emit frameProcessed(vision);
    }

    // ── 诊断帧录制(2026-07-25 用户令: 读图看真实场面, 不再只靠日志推断场上动态) ──
    // 比赛/归位期间每30帧(~0.5s@60fps)把 FieldViewWidget 战术俯视图(车号/坐标/轮速/
    // 角色名/球/对手全标注)存成 PNG 到 exe目录/debug_frames/, 供离线按帧序阅读
    // "卡死/无解围/协同散没散开/补射对不对准门"。开赛/归位时清空重置(见 onStartGame)。
    if ((isRunning_ || isHoming_) && fieldView_ && dataRecorder_.isRecording()) {
        // 墙钟1.5s一张JPEG(2026-07-28 真机实锤: 0.4s×870KB PNG=UI线程30-80ms编码
        // →开始即掉到60fps, PERF"分段和≠总耗"的隐形大头。JPEG-85编码快~10倍,
        // 诊断阅读(AI看图)无损失; 1.5s间隔对逐段复盘依然够密)
        static QElapsedTimer pngClock;
        static int pngSeq = 0;
        bool shoot = false;
        if (!pngClock.isValid()) { pngClock.start(); shoot = true; }
        else if (pngClock.elapsed() >= 1500) { pngClock.restart(); shoot = true; }
        if (shoot && pngSeq < 9000) {
            const QString ddir = QCoreApplication::applicationDirPath() + "/debug_frames";
            QDir().mkpath(ddir);
            fieldView_->grab().save(QStringLiteral("%1/f%2.jpg").arg(ddir)
                .arg(pngSeq++, 5, 10, QLatin1Char('0')), "JPG", 85);
        }
        ++diagFrame_;
    }

    } catch (const cv::Exception& e) {
        lostFrameCount_++;
        LOGE("UI", "cv::Exception in runPipeline: %s", e.what());
        // 跳过这一帧，下一帧继续
        return;
    } catch (const std::exception& e) {
        lostFrameCount_++;
        LOGE("UI", "std::exception in runPipeline: %s", e.what());
        return;
    }

    // (处理率计数已挪至本函数头部——策略门之前, 数每个视觉帧, 与右下标签口径一致)
}

// ── A逐帧遥测(2026-07-26, task#17): 每帧一行 Compact JSON → debug_frames/telemetry.jsonl ──
// 纯观测: 只读引擎 const accessor / vision / 已下发的 cmds 副本, 绝不改决策或轮速。主坐标系=
// 引擎信念系(我门x=0, Y上, cm); oppIdent 是唯一原始相机系字段(显式 frame:"raw" 标注)。
void MainWindow::writeTelemetry(const VisionResult& vision,
                               const std::array<WheelVelocity, 12>& cmds) {
    if (!telemFile_) {
        const QString ddir = QCoreApplication::applicationDirPath() + "/debug_frames";
        QDir().mkpath(ddir);
        telemFile_ = new QFile(ddir + "/telemetry.jsonl");
        if (!telemFile_->open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
            delete telemFile_; telemFile_ = nullptr; return;
        }
    }
    const auto& se      = strategyEngine_;
    const auto& oe      = se.opponentEstimate();
    const auto  roles   = se.carRoles();
    const auto  targets = se.carTargets();
    const auto& rb      = se.robots();
    static const char* kArch[] = {"均衡","高压全攻","龟缩防守","侧重上路","侧重下路"};

    QJsonObject o;
    o["frame"] = diagFrame_;
    o["t"]     = vision.timestamp;
    o["conv"]  = QStringLiteral("engine");
    o["half"]  = se.fieldHalf();

    const Vec2 bb = se.ballBelief();
    QJsonObject ball; ball["x"]=bb.x; ball["y"]=bb.y; ball["vis"]=vision.ballVisible;
    o["ball"] = ball;

    QJsonArray ours;
    for (int c = 1; c <= 5; ++c) {
        QJsonObject r;
        r["no"]=c; r["x"]=rb[c].x; r["y"]=rb[c].y; r["th"]=rb[c].theta;
        r["role"]=roles[c]; r["roleName"]=FieldViewWidget::roleShortName(roles[c]);
        r["tx"]=targets[c].x; r["ty"]=targets[c].y;
        r["wL"]=cmds[c].left; r["wR"]=cmds[c].right;
        r["det"]=se.carDetected(c);
        ours.append(r);
    }
    o["ours"] = ours;

    QJsonArray opp;
    for (int i = 0; i < vision.numOpponents && i < 5; ++i) {
        Vec2 op = se.opponentPos(i+1);
        QJsonObject r;
        r["slot"]=i; r["x"]=op.x; r["y"]=op.y; r["vx"]=oe.vel[i].x; r["vy"]=oe.vel[i].y;
        opp.append(r);
    }
    o["opp"] = opp;

    QJsonArray oppId;
    for (int i = 0; i < vision.numOppIdent && i < 5; ++i) {
        QJsonObject r;
        r["no"]=vision.oppIdentIDs[i];
        r["x"]=vision.oppIdentWorld[i].x; r["y"]=vision.oppIdentWorld[i].y; r["th"]=vision.oppIdentWorld[i].theta;
        oppId.append(r);
    }
    QJsonObject oid; oid["frame"]=QStringLiteral("raw"); oid["list"]=oppId;
    o["oppIdent"] = oid;

    const int a = (int)oe.archetype;
    QJsonObject om;
    om["arch"]=a; om["archName"]=QString::fromUtf8(kArch[(a>=0&&a<5)?a:0]);
    om["conf"]=oe.obsConf; om["lineX"]=oe.lineX; om["cx"]=oe.centroidX; om["cy"]=oe.centroidY;
    om["spreadY"]=oe.spreadY; om["aggr"]=oe.aggression; om["inOurHalf"]=oe.inOurHalf;
    om["avgSpd"]=oe.avgSpeed; om["peakSpd"]=oe.peakSpeed; om["maxApproach"]=oe.maxApproach;
    om["nApproach"]=oe.nApproaching; om["nearBallSpd"]=oe.nearBallSpeed; om["nearGoalDist"]=oe.nearGoalDist;
    o["oppModel"] = om;

    o["zone"] = se.currentZone();
    o["form"] = se.currentFormation();
    QJsonArray rs; for (int s=0;s<5;++s) rs.append(se.currentRolesDbg(s));
    o["roles"] = rs;

    QJsonObject fl; fl["counter"]=se.counterThreat(); fl["endProc"]=se.endProcessFrame();
    QJsonArray yd, ey, br, rc;
    for (int c=1;c<=5;++c){ yd.append(se.yielding(c)); ey.append(se.envYielding(c)); br.append(se.breaking(c)); rc.append(se.rescuing(c)); }
    fl["yield"]=yd; fl["envYield"]=ey; fl["break"]=br; fl["rescue"]=rc;
    o["flags"] = fl;

    telemFile_->write(QJsonDocument(o).toJson(QJsonDocument::Compact));
    telemFile_->write("\n");
    // 【帧率优化 2026-07-26】不每帧 flush(20次/秒磁盘同步); 靠 QFile 缓冲, 停赛 close 时落盘。
}

// AI 分析: 组装现场上下文(状态栏+诊断快照+game_debug.log 尾) → OpenAI 兼容
// /chat/completions → 回显到 AI 面板。密钥/端点/模型走环境变量, 无密钥则给指引。
void MainWindow::sendAIRequest(const QString& userQuestion) {
    // 密钥/端点/模型: 先读 exe 目录 ai_config.ini(每行 key=值), 环境变量可覆盖
    QString cfgKey, cfgUrl, cfgModel;
    if (QFile f(QCoreApplication::applicationDirPath() + "/ai_config.ini");
        f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        while (!f.atEnd()) {
            const QString line = QString::fromUtf8(f.readLine()).trimmed();
            if (line.startsWith('#') || !line.contains('=')) continue;
            const QString k = line.section('=', 0, 0).trimmed();
            const QString v = line.section('=', 1).trimmed();
            if (k == "key") cfgKey = v;
            else if (k == "url") cfgUrl = v;
            else if (k == "model") cfgModel = v;
        }
    }
    QByteArray key = qgetenv("FIRA_AI_KEY");
    if (key.isEmpty()) key = cfgKey.toUtf8();
    if (key.isEmpty()) {
        aiPanel_->addAIMessage(QStringLiteral(
            "未配置 API 密钥, 两种方式任选(推荐①):\n"
            "① 在 exe 同目录建文本文件 ai_config.ini, 内容三行:\n"
            "     key=sk-你的密钥\n"
            "     url=https://api.deepseek.com/chat/completions\n"
            "     model=deepseek-chat\n"
            "   保存后直接点一键分析即可(不用重启)。\n"
            "② 或设环境变量 FIRA_AI_KEY / FIRA_AI_URL / FIRA_AI_MODEL 后重启软件。\n"
            "密钥在 platform.deepseek.com 注册后创建(也支持任何 OpenAI 兼容服务)。"));
        aiPanel_->setProcessing(false);
        return;
    }
    QString url = qEnvironmentVariable("FIRA_AI_URL",
        cfgUrl.isEmpty() ? QStringLiteral("https://api.deepseek.com/chat/completions") : cfgUrl);
    QString model = qEnvironmentVariable("FIRA_AI_MODEL",
        cfgModel.isEmpty() ? QStringLiteral("deepseek-chat") : cfgModel);

    // ── 现场上下文 ──
    QString ctx;
    ctx += QStringLiteral("[运行状态] %1 | %2 | %3 | 识别车圈见画面\n")
               .arg(stateLabel_->text(), freqLabel_->text(), fpsLabel_->text());
    ctx += QStringLiteral("[诊断快照]\n%1\n").arg(diagPanel_->snapshotText());
    if (QFile f(QStringLiteral("game_debug.log")); f.open(QIODevice::ReadOnly)) {
        // 只取日志尾(策略每15帧一段: zone/form/每车角色·站位·轮速)
        const qint64 tail = 3000;
        if (f.size() > tail) f.seek(f.size() - tail);
        ctx += QStringLiteral("[game_debug.log 尾]\n%1\n")
                   .arg(QString::fromUtf8(f.readAll()));
    }

    QJsonObject sys{{"role", "system"},
        {"content", QStringLiteral(
            "你是 FIRA MiroSot 5v5 机器人足球上位机的现场故障诊断专家。"
            "系统链路: 大恒相机→HSI采色识别(我方5车含车号朝向/对手主色块/球)→"
            "策略引擎(角色分配+定位球)→USB340发射器(402黄/418蓝)→车。"
            "常见故障: 发射器桥接失败/频率不对/采色丢车/球丢失/半场选反。"
            "根据用户提供的诊断信息给出根因判断与排查步骤, 简洁中文。")}};
    QJsonObject usr{{"role", "user"},
        {"content", ctx + QStringLiteral("\n[问题] ") + userQuestion}};
    QJsonObject body{{"model", model},
                     {"messages", QJsonArray{sys, usr}},
                     {"temperature", 0.3}};

    if (!aiNet_) aiNet_ = new QNetworkAccessManager(this);
    QNetworkRequest req{QUrl(url)};
    req.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
    req.setRawHeader("Authorization", "Bearer " + key);
    QNetworkReply* reply = aiNet_->post(req, QJsonDocument(body).toJson());
    connect(reply, &QNetworkReply::finished, this, [this, reply] {
        reply->deleteLater();
        aiPanel_->setProcessing(false);
        if (reply->error() != QNetworkReply::NoError) {
            aiPanel_->addAIMessage(QStringLiteral("请求失败: %1\n(检查网络/密钥/API地址)")
                                       .arg(reply->errorString()));
            return;
        }
        const auto doc = QJsonDocument::fromJson(reply->readAll());
        const QString text = doc[QStringLiteral("choices")][0]
                                [QStringLiteral("message")]
                                [QStringLiteral("content")].toString();
        aiPanel_->addAIMessage(text.isEmpty()
            ? QStringLiteral("响应解析失败(非 OpenAI 兼容格式?):\n") +
              QString::fromUtf8(doc.toJson()).left(500)
            : text);
    });
}

void MainWindow::syncGameConfig() {
    // 把"比赛"页选择的半场/开球模式/攻防状态同步进策略引擎，
    // 否则引擎永远用初始化时的默认(NormalStart/Attack/Left)，界面选择无效。
    if (!gameControl_) return;
    gameConfig_.mode       = GameMode::MiroSot;
    gameConfig_.fieldHalf  = gameControl_->fieldHalf();
    gameConfig_.startMode  = gameControl_->startMode();
    gameConfig_.startState = gameControl_->startState();
    // ── 内置增强(2026-07-14 起, 优化为纲): 不再提供开关, 应用层恒开 ──
    // 结构体默认值保持 false=忠实, 供回归工装对拍旧版; 真机应用一律启用。
    // 【2026-09-22 删除】名额帽、禁区人数守卫、开球强制回半场、弧形双卫、射门通道规划、
    // 快速捕球、贴球锁定均已从代码中删除(仿真消融: 不开裁判的纯对攻下均拖累进攻或防守)。
    gameConfig_.kickerFallback       = true;   // 保险: 开球手失联就近降级(消融测无害)
    gameConfig_.attackRescue         = true;   // 保险: 主攻远球救援(真车极限环修复)
    // 【用户令 2026-07-24】互撞解锁+环境卡死解锁(倒车/换边/侧移断路器)全部
    // 停用——根因(家点被占/冻结时钟/开球窗硬撑/门口等位过度)逐一修掉后,
    // 这些自动腾挪只剩"抽风"观感。车顶死一律人工处理, 车不许自作主张动。
    gameConfig_.mutualUnstick        = false;
    gameConfig_.envUnstick           = false;
    gameConfig_.standoffBreaker      = true;   // 保险: 拉锯断路器(2026-07-19 让死拉锯7次实锤)
    // 【用户令 2026-07-24·老版完整还原】归位摩擦地板也关——归位链路逐字回到
    // 陈旭东原版(ToPositionN+AvoidALLRobots+AvoidBall+到位转向), 零附加层。
    gameConfig_.homingFrictionFloor  = false;
    gameConfig_.lostCarCoast         = true;   // 保险: 丢失滑行(2026-07-16 识别闪断趴窝实锤)
    gameConfig_.debugGameLog         = debugGameLogCfg_;   // vision_tune.ini 可关(每15帧fopen追加是盘写开销)
    gameConfig_.strategyRateScale    = strategyHz_ / 25.0; // 我方帧常数按节拍等比换算(原版常数不动)
    gameConfig_.dqDirect   = gameControl_->dqDirect();
    gameConfig_.dqsmDirect = gameControl_->dqsmDirect();
    fira::strategy::setTunables(deployTunables());   // 唯一版本: 部署参数写死
    strategyEngine_.initialize(gameConfig_);
}

void MainWindow::closeVisionAudit() {
    if(tuningTrials_)tuningTrials_->finishTrial();
    if (auditImageFuture_.valid()) {
        const bool saved = auditImageFuture_.get();
        if (auditFile_) {
            QJsonObject end;end["event"]="last_image_completion";end["saved"]=saved;
            auditFile_->write(QJsonDocument(end).toJson(QJsonDocument::Compact)+"\n");
        }
    }
    if (auditFile_) { auditFile_->flush(); auditFile_->close(); delete auditFile_; auditFile_=nullptr; }
}

void MainWindow::writeVisionAudit(const VisionResult& v, const cv::Mat& bgr) {
    if(tuningTrials_)tuningTrials_->observe(v,std13Runner_.status().shooting);
    if (!auditFile_) return;
    const double canonicalX=goalRecordRight_?220-v.ball.x:v.ball.x;
    const double canonicalY=goalRecordRight_?v.ball.y:180-v.ball.y;
    if(auto hit=goalLineRecorder_.update(v.ballVisible,canonicalX,canonicalY,v.hostCaptureUtcMs)){
        QJsonObject event;event["event"]=hit->crossed?"goal_line_crossing":"goal_line_contact";
        event["utc_ms"]=double(hit->utcMs);event["elapsed_s"]=(hit->utcMs-goalRecordStartMs_)/1000.0;
        event["canonical_x"]=220;event["canonical_y"]=hit->y;event["interpolation_alpha"]=hit->alpha;
        event["previous_utc_ms"]=double(hit->previousMs);event["current_utc_ms"]=double(hit->currentMs);
        event["previous_x"]=hit->previousX;event["previous_y"]=hit->previousY;
        event["current_x"]=hit->currentX;event["current_y"]=hit->currentY;
        event["frame"]=double(auditFrame_);event["robot"]=std13Panel_->params().robotNo;
        event["evidence"]=hit->crossed?"vision reports ball beyond goal line":"vision reaches line; clamped coordinates cannot confirm crossing";
        if(tuningTrials_)tuningTrials_->recordGoal(event);
        auditFile_->write(QJsonDocument(event).toJson(QJsonDocument::Compact)+"\n");auditFile_->flush();
        QFile summary(auditDir_+"/goal_point.json");if(summary.open(QIODevice::WriteOnly))summary.write(QJsonDocument(event).toJson(QJsonDocument::Indented));
        Vec2 point{goalRecordRight_?0.0:220.0,goalRecordRight_?hit->y:180-hit->y};
        fieldView_->setGoalLineHit(point,hit->y,(hit->utcMs-goalRecordStartMs_)/1000.0,hit->crossed);
    }
    QJsonObject o;
    o["event"]="vision"; o["frame"]=double(auditFrame_++);
    o["capture_utc_ms"]=double(v.hostCaptureUtcMs);
    o["capture_utc"]=QDateTime::fromMSecsSinceEpoch(v.hostCaptureUtcMs,Qt::UTC).toString(Qt::ISODateWithMs);
    o["result_utc_ms"]=double(QDateTime::currentMSecsSinceEpoch());
    o["vision_monotonic_s"]=v.timestamp;
    o["coordinates"]="vision world cm, y down; theta radians; pixel coordinates original BGR";
    o["num_our"]=v.numOurRobots; o["team_blobs"]=v.numTeamBlobs;
    o["dense_scan"]=v.visionDenseScan;
    QJsonArray robots;
    for(int i=0;i<v.numOurRobots;++i) {
        QJsonObject r; r["robot"]=v.robotIDs[i]+1;
        r["x"]=v.ourRobots[i].x; r["y"]=v.ourRobots[i].y; r["theta"]=v.ourRobots[i].theta;
        r["px"]=v.ourRobotsPixel[i].x; r["py"]=v.ourRobotsPixel[i].y;
        robots.append(r);
    }
    o["robots"]=robots;
    QJsonObject ball;ball["visible"]=v.ballVisible;ball["x"]=v.ball.x;ball["y"]=v.ball.y;
    ball["px"]=v.ballPixel.x;ball["py"]=v.ballPixel.y;o["ball"]=ball;
    // Disk compression runs off the control thread. Explicitly record skipped
    // images rather than blocking control or accumulating unbounded image memory.
    if (auditImageFuture_.valid() && auditImageFuture_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
        o["previous_image_saved"]=auditImageFuture_.get();
    }
    if (!auditImageFuture_.valid() && !bgr.empty()) {
        const QString relative=QString("frames/%1_%2.jpg").arg(auditFrame_-1,6,10,QChar('0')).arg(v.hostCaptureUtcMs);
        o["image"]=relative;o["image_status"]="queued; verify file exists";
        QImage image(bgr.data,bgr.cols,bgr.rows,static_cast<int>(bgr.step),QImage::Format_BGR888);
        QImage owned=image.copy();const QString path=auditDir_+"/"+relative;
        auditImageFuture_=std::async(std::launch::async,[owned,path]{return owned.save(path,"JPG",85);});
    } else { o["image_status"]="skipped_writer_busy"; }
    auditFile_->write(QJsonDocument(o).toJson(QJsonDocument::Compact)+"\n");
    if(auditFrame_%60==0) auditFile_->flush();
}

void MainWindow::onStartGame() {
    closeVisionAudit();
    syncGameConfig();
    // 13取7 标准动作: 每次开始都从头来(等同旧程序"初始预备")
    std13Active_ = std13Panel_ && std13Panel_->enabled();
    if (std13Active_) {
        if (std13Panel_->selectedCount() != 7) {
            QMessageBox::warning(this, QStringLiteral("13取7"),
                QStringLiteral("13取7 页需要正好勾选 7 个障碍点（当前 %1 个）。").arg(std13Panel_->selectedCount()));
            std13Active_ = false;
            return;
        }
        auto p = std13Panel_->params();
        p.rightHalf = gameControl_->fieldHalf() == FieldHalf::Right;
        p.logDir = (QCoreApplication::applicationDirPath() + "/std13_runs").toStdWString();
        p.trainingEndpointOnly=tuningTrials_ && tuningTrials_->adaptiveSessionActive();
        std13Runner_.prepare(p);
        fieldView_->setShotPreview(p,p.rightHalf);
        fieldView_->beginActualRoute();
        LOGI("STD13", "13取7 标准动作开始: 车%d r2=%.1f %s", p.robotNo, p.r2, p.rightHalf ? "右半场" : "左半场");
    }
    isRunning_ = true;
    if (std13Active_) {
        auditDir_ = QCoreApplication::applicationDirPath()+"/vision_audit/"+
            QDateTime::currentDateTimeUtc().toString("yyyyMMdd_HHmmss_zzz'Z'");
        QDir().mkpath(auditDir_+"/frames");
        auditFile_ = new QFile(auditDir_+"/events.jsonl");
        if (!auditFile_->open(QIODevice::WriteOnly)) { delete auditFile_; auditFile_=nullptr; }
        auditFrame_=0;
        goalLineRecorder_.reset();goalRecordRight_=gameControl_->fieldHalf()==FieldHalf::Right;
        goalRecordStartMs_=QDateTime::currentMSecsSinceEpoch();
        if(tuningTrials_){auto trialParams=std13Panel_->params();trialParams.rightHalf=goalRecordRight_;trialParams.trainingEndpointOnly=tuningTrials_->adaptiveSessionActive();tuningTrials_->beginTrial(trialParams,radioTeamBlue_&&radioTeamBlue_->isChecked(),auditDir_,QString::fromStdWString(std13Runner_.logPath()),goalRecordStartMs_);}
        if (auditFile_) {
            QJsonObject meta;meta["event"]="start";
            meta["utc_ms"]=double(QDateTime::currentMSecsSinceEpoch());
            meta["robot"]=std13Panel_->params().robotNo;
            meta["legacy_run_csv"]=QString::fromStdWString(std13Runner_.logPath());
            meta["build"]=QStringLiteral(__DATE__ " " __TIME__);
            meta["timestamp_meaning"]="capture_utc_ms is host frame receipt before processing, not camera exposure; control is requested/enqueued wheels, not hardware acknowledgement";
            auditFile_->write(QJsonDocument(meta).toJson(QJsonDocument::Compact)+"\n");
        }
        for (const QString& name : {QStringLiteral("post1442.ini"),QStringLiteral("colors.yml"),
             QStringLiteral("parallax.ini"),QStringLiteral("align_correction.ini"),QStringLiteral("calibration.yml"),
             QStringLiteral("calib_signature.txt"),QStringLiteral("groundmap.bin")})
            QFile::copy(QCoreApplication::applicationDirPath()+"/"+name,auditDir_+"/"+name);
        LOGI("STD13", "Timestamped vision audit: %s",auditDir_.toUtf8().constData());
    }
    isHoming_  = false;   // 开始比赛与归位互斥
    fira::VisionEngine::setQuietMode(true);   // 比赛静默: 逐帧视觉诊断I/O停写(提速)
    stateLabel_->setText(QStringLiteral("比赛进行中"));
    if (!grabTimer_->isActive()) grabTimer_->start();
    // 诊断帧: 清空上场、本场从 f00000 重录
    diagFrame_ = 0;
    { QDir dd(QCoreApplication::applicationDirPath() + "/debug_frames");
      for (const QString& f : dd.entryList({QStringLiteral("f*.png")}, QDir::Files)) dd.remove(f); }
    statusBar()->showMessage(QStringLiteral("诊断帧录制中 → debug_frames/(每~0.5秒一张俯视图)"), 4000);
    // A遥测: 关旧句柄、删上场 telemetry.jsonl(本场重录)
    if (telemFile_) { telemFile_->close(); delete telemFile_; telemFile_ = nullptr; }
    QFile::remove(QCoreApplication::applicationDirPath() + "/debug_frames/telemetry.jsonl");
}

void MainWindow::onStopGame() {
    fieldView_->stopActualRoute();
    isRunning_ = false;
    isHoming_ = false;
    // Queue stop before trajectory assessment and disk writes can delay the UI.
    postStop(3);
    closeVisionAudit();
    if (std13Panel_) std13Panel_->showStatus({}, false);
    if (std13Active_) std13Runner_.flushLog();
    isHoming_  = false;
    fira::VisionEngine::setQuietMode(quietVision_);  // 恢复逐帧诊断(quietVision=1则保持静默)
    // 三连发急停(2026-07-20: 单发丢包=车带旧指令永动); 之后由控制环
    // 每200ms持续压零, 直到重新开赛/归位
    stateLabel_->setText(QStringLiteral("已停止"));
    if (telemFile_) { telemFile_->close(); delete telemFile_; telemFile_ = nullptr; }  // 停赛落盘遥测
}

void MainWindow::onResetGame() {
    closeVisionAudit();
    fieldView_->resetRoutePreview();
    // 归位不是"停止+清状态"，而是启动一个把车驱向归位点的控制环，每帧执行。
    // 需要相机在跑（拿到实时车位）；没开则自动开起来。
    syncGameConfig();     // 归位点位表依赖开球模式/攻防，先同步界面选择
    std13Active_=std13Panel_ && std13Panel_->enabled();
    if(std13Active_) {
        auto p=std13Panel_->params();
        p.rightHalf=gameControl_->fieldHalf()==FieldHalf::Right;
        p.logDir=(QCoreApplication::applicationDirPath()+"/std13_runs").toStdWString();
        p.trainingEndpointOnly=tuningTrials_ && tuningTrials_->adaptiveSessionActive();
        std13Runner_.prepareHome(p);
    }
    isRunning_ = false;
    isHoming_  = true;
    if (camera_ && camera_->isOpen() && !grabTimer_->isActive())
        grabTimer_->start();
    stateLabel_->setText(std13Active_ ? QStringLiteral("13取7：执行车归位至大禁区前沿中点") : QStringLiteral("归位中"));
    diagFrame_ = 0;   // 诊断帧: 归位也录(看归位是否干净就位/转圈)
    { QDir dd(QCoreApplication::applicationDirPath() + "/debug_frames");
      for (const QString& f : dd.entryList({QStringLiteral("f*.png")}, QDir::Files)) dd.remove(f); }
    if (telemFile_) { telemFile_->close(); delete telemFile_; telemFile_ = nullptr; }
    QFile::remove(QCoreApplication::applicationDirPath() + "/debug_frames/telemetry.jsonl");
    if (!camera_ || !camera_->isOpen())
        statusBar()->showMessage(
            QStringLiteral("归位需要先打开相机并开始实时显示"), 3000);
}

// ═══════════════════════════════════════════════════════════════
//  一键自动标定(2026-07-20): 空场抓2帧 → auto_calib.py 拟合畸变+单应
//  → --deploy 部署到 exe 目录 → 热加载立即生效(无需重启)
// ═══════════════════════════════════════════════════════════════

void MainWindow::startAutoCalib() {
    if (autoCalibState_ != 0 || autoCalibProc_) {
        statusBar()->showMessage(QStringLiteral("自动标定已在进行中…"), 3000);
        return;
    }
    // 不必手动开设备(2026-07-20): 未在采集就代用户走"开始"路径(其内部会先
    // 开设备再起 25Hz 采集), 起不来(没接相机/被占用)才提示。
    if (!grabTimer_ || !grabTimer_->isActive())
        onStartGrab();
    if (!camera_ || !camera_->isOpen() || !grabTimer_ || !grabTimer_->isActive()) {
        LOGW("UI", "一键自动标定: 相机打不开, 中止");
        QMessageBox::warning(this, QStringLiteral("一键自动标定"),
            QStringLiteral("相机打不开(未连接或被其他程序占用?), 无法自动标定。"));
        return;
    }
    if (autoCalibScriptPath().isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("一键自动标定"),
            QStringLiteral("找不到标定脚本 auto_calib.py。\n\n"
                           "在完整仓库下运行, 或把仓库的 tools 文件夹\n"
                           "整个拷到本程序目录旁(exe目录/tools/auto_calib/)。"));
        return;
    }
    const auto ret = QMessageBox::question(this, QStringLiteral("一键自动标定"),
        QStringLiteral("标定需要【场内空场】: 场地里面的机器人、球、杂物拿走\n"
                       "(拿出场外即可, 镜头视野内没关系)。\n\n"
                       "开始后自动抓帧并拟合畸变+单应, 全程约 5 秒,\n"
                       "完成即自动部署并立即生效, 无需重启。\n\n现在开始?"),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::Yes);
    if (ret != QMessageBox::Yes) return;
    autoCalibFrames_.clear();
    autoCalibOut_.clear();
    autoCalibState_ = 1;
    LOGI("UI", "一键自动标定: 开始, 等待抓取空场帧");
    calibWidget_->setAutoCalibRunning(true);
    calibWidget_->setAutoCalibStatus(QStringLiteral("抓取空场画面…"));
    statusBar()->showMessage(QStringLiteral("自动标定: 抓取空场画面…"));
}

// ── 视差一键校准(2026-07-23): 一台车中心压在【左大禁区上外角】(35,50),
// 由"读数偏移量"反解相机高度 H: 车顶读数被推离天底, 推离系数 k=(H-7.5)/H,
// 令 修正后读数=真值 ⇒ k=r_true/r_raw ⇒ H=7.5/(1-k)。写 parallax.ini 并热生效。──
void MainWindow::calibrateParallax() {
    constexpr double kTrueX = 35.0, kTrueY = 50.0, kCarH = 7.5;
    if (!grabTimer_ || !grabTimer_->isActive() || lastVision_.numOurRobots < 1) {
        QMessageBox::warning(this, QStringLiteral("视差校准"),
            QStringLiteral("请先开始采集, 且场上有且识别到一台我方车\n"
                           "(车中心压在左大禁区上外角线交点上)。"));
        return;
    }
    const cv::Mat& gm = visionEngine_.config().groundMap;
    if (gm.empty()) {
        QMessageBox::warning(this, QStringLiteral("视差校准"),
            QStringLiteral("尚无标定(groundMap 空), 请先完成一键自动标定。"));
        return;
    }
    const cv::Vec2f nc = gm.at<cv::Vec2f>(600, 960);
    const double nx = nc[0], ny = nc[1];
    // 取离目标点最近的车(当前修正后坐标)
    int best = -1; double bd = 1e9;
    for (int i = 0; i < lastVision_.numOurRobots; ++i) {
        const double d = std::hypot(lastVision_.ourRobots[i].x - kTrueX,
                                    lastVision_.ourRobots[i].y - kTrueY);
        if (d < bd) { bd = d; best = i; }
    }
    if (best < 0 || bd > 25.0) {
        QMessageBox::warning(this, QStringLiteral("视差校准"),
            QStringLiteral("没有车靠近校准点(35,50)——请把车中心压在\n"
                           "【左大禁区上外角】线交点上再点(当前最近偏差 %1cm)。")
                .arg(bd, 0, 'f', 0));
        return;
    }
    // 还原未修正读数(当前配置可能已带 H0 修正)
    const double H0 = visionEngine_.config().parallaxCamH;
    const double k0 = (H0 > kCarH * 2.0) ? (H0 - kCarH) / H0 : 1.0;
    const double rawX = nx + (lastVision_.ourRobots[best].x - nx) / k0;
    const double rawY = ny + (lastVision_.ourRobots[best].y - ny) / k0;
    const double rRaw  = std::hypot(rawX - nx, rawY - ny);
    const double rTrue = std::hypot(kTrueX - nx, kTrueY - ny);
    if (rRaw < 20.0) {
        QMessageBox::warning(this, QStringLiteral("视差校准"),
            QStringLiteral("校准点离天底太近(杠杆不足), 无法可靠反解。"));
        return;
    }
    const double k = rTrue / rRaw;
    double H = (k < 0.999) ? kCarH / (1.0 - k) : 1000.0;
    H = std::clamp(H, 60.0, 1000.0);
    // 写档 + 热生效
    QFile pf(exeFilePath("parallax.ini"));
    if (pf.open(QIODevice::WriteOnly | QIODevice::Text)) {
        pf.write(QStringLiteral("# 视差校准(一键)自动写入 %1\ncam_height_cm=%2\n")
                     .arg(QDateTime::currentDateTime().toString("MM-dd HH:mm"))
                     .arg(H, 0, 'f', 0).toUtf8());
    }
    VisionEngine::Config vcfg = visionEngine_.config();
    vcfg.parallaxCamH = H;
    visionEngine_.initialize(vcfg);
    const double fixedX = nx + (rawX - nx) * (H - kCarH) / H;
    const double fixedY = ny + (rawY - ny) * (H - kCarH) / H;
    LOGI("VISION", "视差校准: 车读数(%.1f,%.1f) 真值(35,50) → 相机高度 %.0fcm, "
         "修正后读数(%.1f,%.1f)", lastVision_.ourRobots[best].x,
         lastVision_.ourRobots[best].y, H, fixedX, fixedY);
    QMessageBox::information(this, QStringLiteral("视差校准完成"),
        QStringLiteral("反解相机高度: %1 cm(已写入 parallax.ini 并立即生效)\n"
                       "校准点读数: (%2, %3) → 应≈(35, 50)\n\n"
                       "把车挪到中圈圆心复核一次: 读数应≈(110, 90)。")
            .arg(H, 0, 'f', 0).arg(fixedX, 0, 'f', 1).arg(fixedY, 0, 'f', 1));
}

void MainWindow::launchAutoCalibScript() {
    const QString exeDir = QCoreApplication::applicationDirPath();
    // -u: 不缓冲, 脚本阶段行实时到达(进度回显); --fast: 跳 f 粗扫, 约 3 秒
    QStringList args{QStringLiteral("-u"), autoCalibScriptPath()};
    args << autoCalibFrames_;
    args << "--out" << calibDataDir();
    args << "--fast";
    if (QFile::exists(exeDir + "/calibration.yml"))
        args << "--manual-yml" << exeDir + "/calibration.yml";
    args << "--deploy" << exeDir;

    autoCalibProc_ = new QProcess(this);
    autoCalibProc_->setWorkingDirectory(exeDir);
    autoCalibProc_->setProcessChannelMode(QProcess::MergedChannels);
    // 中文输出防乱码(2026-07-24 实锤): Windows 下 Python 对管道默认 GBK 编码,
    // 这边按 UTF-8 解 → 报错全成"����"。强制脚本侧 UTF-8。
    {
        QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
        env.insert(QStringLiteral("PYTHONIOENCODING"), QStringLiteral("utf-8"));
        env.insert(QStringLiteral("PYTHONUTF8"), QStringLiteral("1"));
        autoCalibProc_->setProcessEnvironment(env);
    }
    // 实时进度: 脚本每完成一个阶段打一行(检测/优化/烘焙/部署), 直接回显到
    // 标定页状态行+状态栏——用户不再面对黑盒等待。
    connect(autoCalibProc_, &QProcess::readyReadStandardOutput, this, [this] {
        if (!autoCalibProc_) return;
        const QString chunk = QString::fromUtf8(autoCalibProc_->readAllStandardOutput());
        autoCalibOut_ += chunk;
        const QStringList lines = chunk.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
        if (!lines.isEmpty()) {
            const QString last = lines.last().trimmed();
            calibWidget_->setAutoCalibStatus(last);
            statusBar()->showMessage(QStringLiteral("自动标定: %1").arg(last));
        }
    });
    connect(autoCalibProc_, &QProcess::errorOccurred, this,
            [this](QProcess::ProcessError err) {
        if (err != QProcess::FailedToStart || !autoCalibProc_) return;
        autoCalibProc_->deleteLater();
        autoCalibProc_ = nullptr;
        autoCalibState_ = 0;
        calibWidget_->setAutoCalibRunning(false);
        calibWidget_->setAutoCalibStatus(QStringLiteral("失败: python 启动不了"));
        LOGE("UI", "一键自动标定: python 启动失败(未安装或不在 PATH)");
        statusBar()->clearMessage();
        QMessageBox::critical(this, QStringLiteral("自动标定失败"),
            QStringLiteral("python 启动失败(未安装或不在 PATH)。\n"
                           "本功能需要: python + numpy + scipy + opencv-python。\n"
                           "装好后重试, 或按 SOP 手动运行 tools/auto_calib/auto_calib.py。"));
    });
    connect(autoCalibProc_,
            QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
            [this](int code, QProcess::ExitStatus st) {
        autoCalibOut_ += QString::fromUtf8(autoCalibProc_->readAll());
        const QString out = autoCalibOut_;
        autoCalibProc_->deleteLater();
        autoCalibProc_ = nullptr;
        autoCalibState_ = 0;
        calibWidget_->setAutoCalibRunning(false);
        statusBar()->clearMessage();
        if (st != QProcess::NormalExit || code != 0) {
            const QStringList lines = out.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
            const QStringList tail = lines.mid(qMax(0, lines.size() - 12));
            LOGE("UI", "一键自动标定: 脚本失败 退出码=%d 输出末尾: %s", code,
                 tail.join(QStringLiteral(" | ")).toUtf8().constData());
            calibWidget_->setAutoCalibStatus(QStringLiteral("失败(退出码 %1), 详见弹窗").arg(code));
            // 方位化诊断(2026-07-24): 边界覆盖失败直接翻译成"哪边暗/挡"的人话,
            // 不让用户面对 Python 堆栈猜谜(实锤: wallL 覆盖8% = 左缘暗角泡掉白线)。
            QString hint;
            // Match the terminal error, not earlier recoverable wall warnings.
            const QString fatal = out.section(QStringLiteral("RuntimeError:"), -1);
            if (fatal.contains(QStringLiteral("center")))
                hint = QStringLiteral("\n\n诊断: 中线检测失败。请核对原始帧、白线掩膜与搜索位置；"
                                      "机位变化、线宽或遮挡都可能导致失败，不能直接认定曝光不足。");
            else if (fatal.contains(QStringLiteral("wallL")))
                hint = QStringLiteral("\n\n诊断: 左侧边界检测失败，请核对搜索位置与白线掩膜。");
            else if (fatal.contains(QStringLiteral("wallR")))
                hint = QStringLiteral("\n\n诊断: 右侧边界检测失败，请核对搜索位置与白线掩膜。");
            else if (fatal.contains(QStringLiteral("上边界")) || fatal.contains(QStringLiteral("下边界")))
                hint = QStringLiteral("\n\n诊断: 上/下边界检测失败，请核对原始帧与白线掩膜。");
            else if (fatal.contains(QStringLiteral("旋转")))
                hint = QStringLiteral("\n\n诊断: 场地在画面中旋转超容差——请转正相机(实时画面里中场线竖直), 再重新标定。");
            else if (fatal.contains(QStringLiteral("覆盖")))
                hint = QStringLiteral("\n\n诊断: 场地线有效检出不足，请核对失败帧与白线掩膜，勿仅凭此判断曝光不足。");
            QMessageBox::critical(this, QStringLiteral("自动标定失败"),
                QStringLiteral("标定脚本退出码 %1。输出末尾:\n\n%2%3\n\n"
                               "复核 calib_data/auto_calib_debug/ 的检出图后重试。")
                    .arg(code).arg(tail.join(QLatin1Char('\n'))).arg(hint));
            return;
        }
        // 成功: 热加载新表(与启动路径同一加载器+同一注入方式), 立即生效
        QFile::remove(exeFilePath("align_correction.ini"));   // 新标定=新基准, 修正清零
        loadCalibSignature();   // 失配自检签名同步热加载(报警状态一并复位)
        cv::Mat m = Calibration::loadGroundMapBin(exeFilePathStd("groundmap.bin"),
                                                  cv::Size(1920, 1200));
        if (m.empty()) {
            LOGE("UI", "一键自动标定: 脚本成功但部署表加载失败(groundmap.bin)");
            calibWidget_->setAutoCalibStatus(QStringLiteral("异常: 部署表加载失败"));
            QMessageBox::critical(this, QStringLiteral("自动标定异常"),
                QStringLiteral("脚本成功但部署的 groundmap.bin 加载失败——"
                               "请查看诊断页日志并重启软件。"));
            return;
        }
        VisionEngine::Config vcfg = visionEngine_.config();
        vcfg.groundMap = m;
        visionEngine_.initialize(vcfg);
        fieldBoundaryRaw_ = fieldBoundaryFromMap(m);             // 标定系原稿同步刷新
        boxPolysRaw_ = boxPolysFromMap(m);
        fieldView_->setShotProjection(shotProjectionFromMap(m,&visionEngine_));
        updateBoundaryOverlay();                                 // 新标定=修正已清零, 画原稿
        calibLabel_->setText(QStringLiteral("标定: 自动bin(%1)").arg(
            QDateTime::currentDateTime().toString(QStringLiteral("MM-dd HH:mm"))));
        calibLabel_->setStyleSheet(QString());
        calibLabel_->setToolTip(QStringLiteral(
            "自动标定表 groundmap.bin 已生效，括号内为标定完成时间。\n"
            "手动重标定会将其停用(改名 .stale)。"));
        cv::Vec2f pc = m.at<cv::Vec2f>(600, 960);
        LOGI("VISION", "一键自动标定完成并热加载: 像素(960,600)→世界(%.1f,%.1f)cm",
             pc[0], pc[1]);
        // 报告 RMS 摘要(脚本输出行: "地标重投影: RMS=0.699cm max=1.274cm");
        // RMS>1.5cm(换场地/白线状态差)降级为警告, 引导人工复核检出图。
        QString rmsNote;
        double rmsVal = -1.0;
        const QRegularExpressionMatch mm =
            QRegularExpression(QStringLiteral("地标重投影: RMS=([0-9.]+)cm max=([0-9.]+)cm"))
                .match(out);
        if (mm.hasMatch()) {
            rmsVal = mm.captured(1).toDouble();
            rmsNote = QStringLiteral("地标重投影 RMS=%1cm, max=%2cm(≤1cm 为优)\n\n")
                          .arg(mm.captured(1), mm.captured(2));
        }
        LOGI("UI", "一键自动标定: 成功%s, RMS=%s max=%s",
             rmsVal > 1.5 ? "(精度存疑)" : "",
             mm.hasMatch() ? mm.captured(1).toUtf8().constData() : "?",
             mm.hasMatch() ? mm.captured(2).toUtf8().constData() : "?");
        calibWidget_->setAutoCalibStatus(
            QStringLiteral("完成并已生效: %1").arg(
                mm.hasMatch() ? QStringLiteral("RMS=%1cm").arg(mm.captured(1))
                              : QStringLiteral("详见报告")));
        if (rmsVal > 1.5) {
            QMessageBox::warning(this, QStringLiteral("自动标定完成(精度存疑)"),
                QStringLiteral("标定已生效, 但精度低于预期:\n\n%1"
                               "多见于换场地/白线磨损/光照变化。请打开\n"
                               "calib_data/auto_calib_debug/*_features.png 确认\n"
                               "检出线没吸到杂物或阴影, 存疑就清场重标一次。")
                    .arg(rmsNote));
        } else {
            QMessageBox::information(this, QStringLiteral("自动标定完成"),
                QStringLiteral("标定完成并已生效, 无需重启。\n\n%1"
                               "报告: calib_data/auto_calib_report.md\n"
                               "复核图: calib_data/auto_calib_debug/\n"
                               "建议: 把机器人放到中圈圆心, 核对坐标读数≈(110,90)。")
                    .arg(rmsNote));
        }
    });
    LOGI("UI", "一键自动标定: 起脚本 python %s",
         args.join(QLatin1Char(' ')).toUtf8().constData());
    autoCalibProc_->start(QStringLiteral("python"), args);
    calibWidget_->setAutoCalibStatus(QStringLiteral("拟合中(后台 python)…"));
    statusBar()->showMessage(QStringLiteral("自动标定拟合中(最长约2分钟)…"));
    // 超时保险: 300 秒(2026-07-28 真机实锤: 90s 把一次已收敛到 RMS=2.36cm 的
    // 标定在优化尾段强杀, 且失败路径不清 align_correction/不热加载 → 磁盘留
    // 半截状态+回正对着旧表来回找补。本场景全流程实测 ~90-120s)。
    QTimer::singleShot(300 * 1000, this, [this] {
        if (autoCalibProc_ && autoCalibProc_->state() != QProcess::NotRunning) {
            LOGW("UI", "自动标定脚本超时(300秒), 强制终止");
            autoCalibProc_->kill();
        }
    });
}

} // namespace fira::ui







