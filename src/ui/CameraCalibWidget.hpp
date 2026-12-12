#pragma once
/// @file CameraCalibWidget.hpp
/// @brief 相机标定属性页 — 16 点手动标定
/// @date 2026-07-08
///
/// 替代原版 MFC CPropBoundset

#include <QWidget>
#include <QPushButton>
#include <QLabel>
#include <QSpinBox>
#include <opencv2/core.hpp>
#include "core/Types.hpp"

namespace fira::ui {

class CameraCalibWidget : public QWidget {
    Q_OBJECT

public:
    explicit CameraCalibWidget(QWidget* parent = nullptr);

    /// Get current calibration parameters.
    CameraParams params() const;

    /// 一键自动标定的实时状态行(MainWindow 把脚本 stdout 逐行喂进来)。
    void setAutoCalibStatus(const QString& text);
    /// 运行中置 true: 禁用按钮+改文案, 完成/失败后置 false 恢复。
    void setAutoCalibRunning(bool running);
    /// 窗口缩放因子(MainWindow resizeEvent 驱动): 等比放大本页写死尺寸的控件。
    void setUiScale(double f);

signals:
    void calibrationUpdated(const CameraParams& params);
    /// 一键自动标定(空场): 抓帧→离线拟合→部署→热加载, 流程在 MainWindow。
    void autoCalibRequested();
    /// 视差一键校准: 一台车放在左大禁区上外角(35,50), 自动反解相机高度。
    void parallaxCalibRequested();
    void calibModeEntered();   // 【修复标定】进入标定模式 → MainWindow 切换软触发
    void calibModeExited();    // 【修复标定】退出标定模式 → MainWindow 恢复连续采集
    void grabOneFrame();       // 【修复标定】请求抓取单帧

    /// 叠加层状态变化（十字准线位置 + 已记录点，源图像坐标）
    /// → MainWindow 转发给 FieldViewWidget 画出来。
    void overlayChanged(QPointF crosshair, const QVector<QPointF>& points);

public slots:
    /// 点击视频画面粗定位十字准线（源图像坐标），再用方向键微调。
    void setCrosshair(QPoint sourcePos);

private slots:
    void onMoveUp();
    void onMoveDown();
    void onMoveLeft();
    void onMoveRight();
    void onRecordPoint();
    void onRepealPoint();
    void onCalibrate();

private:
    void updateCrosshairDisplay();
    void emitOverlay();   ///< 把当前准线+记录点发给画面层

    // Point selection
    int currentPoint_ = 0;
    std::vector<cv::Point2f> imagePoints_;
    std::vector<Vec2>        worldPoints_;
    cv::Point2f crosshair_{960, 600}; // center of 1920x1200
    int stepSize_ = 1;

    // UI elements
    QPushButton* btnUp_     = nullptr;
    QPushButton* btnDown_   = nullptr;
    QPushButton* btnLeft_   = nullptr;
    QPushButton* btnRight_  = nullptr;
    QPushButton* btnRecord_ = nullptr;
    QPushButton* btnRepeal_ = nullptr;
    QPushButton* btnCalib_  = nullptr;
    QPushButton* btnAutoCalib_ = nullptr;
    QLabel*      statusLabel_ = nullptr;
    QLabel*      autoStatusLabel_ = nullptr;   // 一键标定实时进度/结果行

    // ── 16 个标定点的世界坐标（2026-07-08 按实际标定顺序配置）──
    // 坐标系约定：x=0 左门线 → x=220 右门线；y=0 上边线 → y=180 下边线
    // （Y 沿图像向下，与视觉输出一致，策略引擎 preProcess 里统一翻转。
    //  如果实测发现机器人上下行为颠倒，说明相机装反了，把 worldY_
    //  整列做 180-y 即可。）
    // 场地参数：大禁区深 35cm、y∈[50,130]（老版 OutOfForbbidenZone 同值）；
    // 中圈半径按 FIRA 规则 25cm（第 12/15 点用到，若你们场地不同改这两行）。
    //
    // 点序（对照现场标定截图）：
    //   1 左上角        2 上边线中点     3 右上角
    //   4 右门线×禁区上  5 右门线×禁区下  6 右下角
    //   7 下边线中点     8 左下角        9 左门线×禁区下
    //  10 左门线×禁区上 11 左禁区上外角  12 中圈上交点
    //  13 右禁区上外角  14 右禁区下外角  15 中圈下交点
    //  16 左禁区下外角
    static constexpr int kNumCalibPoints = 16;
    float worldX_[kNumCalibPoints] = {
          0, 110, 220, 220, 220, 220, 110,   0,
          0,   0,  35, 110, 185, 185, 110,  35
    };
    float worldY_[kNumCalibPoints] = {
          0,   0,   0,  50, 130, 180, 180, 180,
        130,  50,  50,  65,  50, 130, 115, 130
    };
    /// 各点的中文名称（记录时状态栏提示"下一点对准哪里"）
    static const char* pointName(int i);
};

} // namespace fira::ui
