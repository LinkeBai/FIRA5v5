#pragma once
/// @file ColorTunerWidget.hpp
/// @brief HSI 颜色阈值调参页 — 替代原版 MFC CPropColor
/// @date 2026-07-08
///
/// 2026-07-08：补齐老版本缺失的两个控件（原 CODE_MAPPING "待补功能"）：
///  - HSI 圆形颜色显示 + I 直方图（HsiColorWidgets.hpp）
///  - 颜色采样放大区（ZoomSampleWidget.hpp）+ 放大/清除按钮
/// 采样分析逻辑移植自 CPropColor::ColorAnalyse() line 584-639。

#include <QWidget>
#include <QScrollBar>
#include <QLineEdit>
#include <QRadioButton>
#include <QCheckBox>
#include <QPushButton>
#include <QLabel>
#include <opencv2/core.hpp>
#include <vector>
#include "core/Types.hpp"

namespace fira::ui {

class HsiWheelWidget;
class IntensityHistogramWidget;
class ZoomSampleWidget;

class ColorTunerWidget : public QWidget {
    Q_OBJECT

public:
    explicit ColorTunerWidget(QWidget* parent = nullptr);

    /// Get current threshold table.
    ColorThresholdTable thresholds() const { return thresholds_; }

    /// 窗口缩放因子(MainWindow resizeEvent 驱动): 等比放大本页写死尺寸的控件
    /// (采色放大镜/HSI色轮/直方图内部绘制均为逻辑坐标+p.scale, 改尺寸即正确渲染)。
    void setUiScale(double f);

    /// 保存/读取全部 8 个对象的 HSI 阈值(cv::FileStorage YAML)。
    /// loadThresholds 读后会刷新 UI 并发 thresholdsChanged（下发视觉引擎）。
    /// 存档带 team_is_yellow 字段; 加载时若与当前队色不符自动对调 TEAM/OPP 行。
    bool saveThresholds(const QString& path) const;
    bool loadThresholds(const QString& path);

    /// 队色(黄/蓝)。由「队色(发射频率)」单选驱动(2026-07-15 起取代"互换黄蓝"
    /// 按钮): 切换时 TEAM↔OPP 两行阈值(含附加小盒)自动对调并下发视觉引擎。
    void setTeamIsYellow(bool yellow);
    bool teamIsYellow() const { return teamIsYellow_; }

public slots:
    /// 缓存最近一帧（BGR）。点击"放大"按钮时抓取该帧到放大区
    /// （对应老版本 Enlarge 按钮从主画面 StretchBlt 抓图的交互）。
    void setFrame(const cv::Mat& bgr);

    /// 主画面拖选的采样区域（源图像坐标，原 m_Rect）。
    /// "放大"按钮优先放大该选区；无选区时放大整帧。
    void setSelectedRegion(QRect region);

    /// 主画面单击某点（源图像坐标）→ 取周围 21×21 一小块自动设阈值，免拖选。
    void sampleAround(QPoint srcPixel);

signals:
    void thresholdsChanged(const ColorThresholdTable& t);

private slots:
    void onObjectChanged();
    void onScrollChanged();
    void onEditChanged();
    void onColorTestToggled(bool checked);
    void onSampleClicked();
    void onEnlargeClicked();
    void onCleanClicked();
    void onUndoClicked();   ///< 撤销上一次采样(误采累加后回退,可连点多级)

private:
    void updateFromSliders();
    void updateSlidersFromThreshold();
    void refreshHsiDisplays();
    /// 由一组采样像素的 HSI 统计自动设当前对象阈值（含色相环绕）。
    void applyAutoThreshold(const std::vector<int>& hVals,
                            int sLo, int sHi, int iLo, int iHi);
    /// 原 CPropColor::ColorAnalyse()：统计放大区多边形内像素的 HSI，
    /// 画到色盘 + I 直方图。
    void analyzeSample();
    int  currentObject() const;

    ColorThresholdTable thresholds_;
    cv::Mat lastFrame_;   ///< 最近一帧 BGR（供放大区抓取）
    QRect selectedRegion_; ///< 主画面拖选区（源图像坐标，原 m_Rect）；空=整帧

    HsiWheelWidget* hsiWheel_ = nullptr;
    IntensityHistogramWidget* histogram_ = nullptr;
    ZoomSampleWidget* zoomArea_ = nullptr;
    QPushButton* enlargeBtn_ = nullptr;
    QPushButton* cleanBtn_ = nullptr;
    QCheckBox*   accumulateCheck_ = nullptr;   ///< 累加采样：勾上后多次点击追加
    QCheckBox*   unionModeCheck_ = nullptr;     ///< 并集模式：勾=连续扩大主盒(旧行为); 不勾=离散小盒
    QPushButton* undoBtn_ = nullptr;           ///< 撤销上次采样
    std::vector<ColorThresholdTable> undoStack_;  ///< 每次采样前的阈值快照(多级撤销)
    bool teamIsYellow_ = true;   ///< 当前队色(与 MainWindow 队色单选同步, 默认黄)
    void swapTeamOppRows();      ///< TEAM↔OPP 整行对调(含附加小盒)+刷新+下发

    // Object selection（老版 8 个：TEAM/MEM1-5/BALL/OPP）
    QRadioButton* radioTeam_  = nullptr;
    QRadioButton* radioMemb1_ = nullptr;
    QRadioButton* radioMemb2_ = nullptr;
    QRadioButton* radioMemb3_ = nullptr;
    QRadioButton* radioMemb4_ = nullptr;
    QRadioButton* radioMemb5_ = nullptr;
    QRadioButton* radioBall_  = nullptr;
    QRadioButton* radioOpp_   = nullptr;
    QPushButton*  btnColorTest_ = nullptr;   ///< 原 IDC_BTN_COLORTEST "颜色测试（单帧）"

    // H/S/I sliders + edits
    QScrollBar* scrollHMin_ = nullptr;
    QScrollBar* scrollHMax_ = nullptr;
    QScrollBar* scrollSMin_ = nullptr;
    QScrollBar* scrollSMax_ = nullptr;
    QScrollBar* scrollIMin_ = nullptr;
    QScrollBar* scrollIMax_ = nullptr;

    QLineEdit* editHMin_ = nullptr;
    QLineEdit* editHMax_ = nullptr;
    QLineEdit* editSMin_ = nullptr;
    QLineEdit* editSMax_ = nullptr;
    QLineEdit* editIMin_ = nullptr;
    QLineEdit* editIMax_ = nullptr;

    QCheckBox*  colorTestCheck_ = nullptr;
    QPushButton* sampleBtn_     = nullptr;
};

} // namespace fira::ui
