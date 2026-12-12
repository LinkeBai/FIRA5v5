#pragma once
/// @file HsiColorWidgets.hpp
/// @brief HSI 圆形颜色显示 + I 分量直方图 — 移植自老版本 CPropColor
/// @date 2026-07-08
///
/// 对应老版本 CPropColor.cpp：
///   Hsicircle()       line 562 — 200×200 HSI 色盘背景（原加载 HSICir.bmp）
///   UpdateSelect()    line 642 — 在色盘上叠加全部对象的阈值扇环（浅灰）
///   UpdateSelect1()   line 692 — 当前对象的扇环（黑色）
///   ColorAnalyse()    line 584 — 采样像素画到色盘 (100+S·cos H, 100+S·sin H)
///   DrawLine()        line 545 — I 直方图白底 + 红基线
///   DrawPoint()       line 518 — I 直方图蓝色计数柱（截 60px）
///   DrawThresholdLine() line 496 — I 阈值绿色竖线
///
/// 与老版本的实现差异（视觉/语义等价）：
/// - 色盘背景不再依赖运行目录下的 HSICir.bmp 文件，改为程序化生成
///   （同样的极坐标定义：角度=H、半径=S，屏幕 Y 向下），一次生成缓存。
/// - 老版本直接往控件 DC 上画、依赖上次画的内容不被擦除；Qt 版按标准
///   paintEvent 全量重绘，采样点/阈值保存在成员里。

#include <QWidget>
#include <QImage>
#include <QPointF>
#include <vector>
#include "core/Types.hpp"

namespace fira::ui {

/// HSI 色盘：色相=角度、饱和度=半径，叠加阈值扇环和采样点。
/// 内部逻辑坐标固定 200×200（与老版本公式一致），绘制时按控件实际
/// 尺寸等比缩放——老版"采色"页里色盘显示尺寸是 100×100（RC 资源
/// IDC_STATIC_HSICIRCLE, 6,126,100,100），缩放绘制让新版能照此排版
/// 而不超出属性页宽度。
class HsiWheelWidget : public QWidget {
    Q_OBJECT
public:
    /// @param displaySize 显示边长（默认 140px，介于老版 100 和早先的 200 之间）
    explicit HsiWheelWidget(int displaySize = 140, QWidget* parent = nullptr);

    void setThresholds(const ColorThresholdTable& t);
    void setCurrentObject(int index);          ///< 0-7，当前对象扇环画黑色
    void setSamplePoints(std::vector<QPointF> pts);  ///< 色盘坐标系的采样点
    void clearSamples();

protected:
    void paintEvent(QPaintEvent*) override;

private:
    void drawThresholdSector(class QPainter& p, const ColorThreshold& t) const;

    QImage wheelImage_;                ///< 程序化生成的色盘背景（缓存）
    ColorThresholdTable thresholds_{};
    int currentObject_ = 0;
    std::vector<QPointF> samples_;
};

/// I 分量直方图（原 IDC_STATIC_I 控件）：白底 + 红基线 + 蓝计数柱 +
/// 绿阈值线。内部逻辑坐标固定 275×70，绘制时按控件尺寸缩放
/// （老版显示尺寸 123×42，RC 资源 109,127,123,42）。
class IntensityHistogramWidget : public QWidget {
    Q_OBJECT
public:
    /// @param w,h 显示尺寸（默认 190×50）
    explicit IntensityHistogramWidget(int w = 190, int h = 50,
                                      QWidget* parent = nullptr);

    void setHistogram(const std::array<int, 256>& counts);
    void setThreshold(int iMin, int iMax);
    void clearHistogram();

protected:
    void paintEvent(QPaintEvent*) override;

private:
    std::array<int, 256> counts_{};
    int iMin_ = 0;
    int iMax_ = 255;
};

} // namespace fira::ui
