/// @file HsiColorWidgets.cpp
/// @brief HSI 色盘 + I 直方图实现（来源行号见 .hpp）
/// @date 2026-07-08
#include "HsiColorWidgets.hpp"

#include <QPainter>
#include <QPainterPath>
#include <cmath>

namespace fira::ui {

namespace {
constexpr int kWheelSize = 200;   // 老版本 BitBlt(0,0,200,200,...)
constexpr double kCx = 100.0, kCy = 100.0;  // 色盘中心（老版本硬编码 100）
} // namespace

// ═══════════════════════════════════════════════════════════════
//  HsiWheelWidget
// ═══════════════════════════════════════════════════════════════

HsiWheelWidget::HsiWheelWidget(int displaySize, QWidget* parent) : QWidget(parent) {
    setFixedSize(displaySize, displaySize);

    // ── 程序化生成色盘背景（替代 HSICir.bmp）──
    // 极坐标定义与老版本采样点/扇环绘制严格一致：
    //   角度 = H（屏幕坐标 atan2(y-100, x-100)，Y 向下）
    //   半径 = S（0-100 → 0-100 像素）
    // 颜色用 HSV(饱和度=S, 明度=1) 近似渲染——背景只是视觉参考，
    // 老版本的 bmp 同样不是精确的 HSI 反变换。
    wheelImage_ = QImage(kWheelSize, kWheelSize, QImage::Format_ARGB32);
    wheelImage_.fill(Qt::transparent);
    for (int y = 0; y < kWheelSize; ++y) {
        for (int x = 0; x < kWheelSize; ++x) {
            double dx = x - kCx, dy = y - kCy;
            double r = std::sqrt(dx * dx + dy * dy);
            if (r > 100.0) continue;
            double hueRad = std::atan2(dy, dx);
            if (hueRad < 0) hueRad += 2.0 * PI;
            double hueDeg = hueRad * 180.0 / PI;
            QColor c = QColor::fromHsvF(hueDeg / 360.0, r / 100.0, 1.0);
            wheelImage_.setPixelColor(x, y, c);
        }
    }
}

void HsiWheelWidget::setThresholds(const ColorThresholdTable& t) {
    thresholds_ = t;
    update();
}

void HsiWheelWidget::setCurrentObject(int index) {
    currentObject_ = index;
    update();
}

void HsiWheelWidget::setSamplePoints(std::vector<QPointF> pts) {
    samples_ = std::move(pts);
    update();
}

void HsiWheelWidget::clearSamples() {
    samples_.clear();
    update();
}

void HsiWheelWidget::drawThresholdSector(QPainter& p, const ColorThreshold& t) const {
    // 原 UpdateSelect() line 660-684：
    //   内弧半径 = s_min，外弧半径 = s_max，
    //   两条径向线在 h_min/h_max 角度（单位 0.1 度 → /1800*Pi 转弧度）。
    // Qt 的 drawArc 角度以 1/16 度、逆时针为正、0 度在三点钟方向；
    // 老版本屏幕坐标 Y 向下，等价于把角度取负。
    auto drawSector = [&p](int hMin, int hMax, int sMin, int sMax) {
        double h0 = hMin / 10.0;   // 0.1度 → 度
        double h1 = hMax / 10.0;
        double span = h1 - h0;
        if (span < 0) span += 360.0;  // 跨 0 度的色相环绕

        auto arcRect = [](double radius) {
            return QRectF(kCx - radius, kCy - radius, radius * 2.0, radius * 2.0);
        };
        // Y 向下屏幕系 → Qt 逆时针角度系：取负
        int startAngle16 = static_cast<int>(-h1 * 16.0);
        int spanAngle16  = static_cast<int>(span * 16.0);
        p.drawArc(arcRect(sMin), startAngle16, spanAngle16);
        p.drawArc(arcRect(sMax), startAngle16, spanAngle16);

        // 两条径向线（原 MoveTo/LineTo，line 681-684）
        for (double hDeg : {h0, h1}) {
            double rad = hDeg * PI / 180.0;
            QPointF inner(kCx + sMin * std::cos(rad), kCy + sMin * std::sin(rad));
            QPointF outer(kCx + sMax * std::cos(rad), kCy + sMax * std::sin(rad));
            p.drawLine(inner, outer);
        }
    };
    drawSector(t.h_min, t.h_max, t.s_min, t.s_max);          // 主盒
    for (const auto& b : t.extra)                             // 离散附加小盒
        drawSector(b.h_min, b.h_max, b.s_min, b.s_max);
}

void HsiWheelWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    // 逻辑坐标系固定 200×200，按控件实际尺寸等比缩放绘制
    p.scale(width() / static_cast<double>(kWheelSize),
            height() / static_cast<double>(kWheelSize));
    p.drawImage(0, 0, wheelImage_);

    // ── 全部对象的阈值扇环（原 UpdateSelect()：跳过索引 4/5，浅灰）──
    p.setPen(QPen(QColor(212, 208, 200), 1));
    for (int i = 0; i < kNumObjectTypes; ++i) {
        if (i == 4 || i == 5) continue;   // 老版本同样跳过 MEMB4/MEMB5
        if (i == currentObject_) continue; // 当前对象最后画（黑色盖在上面）
        drawThresholdSector(p, thresholds_[i]);
    }

    // ── 当前对象的扇环（原 UpdateSelect1()：黑色）──
    if (currentObject_ >= 0 && currentObject_ < kNumObjectTypes) {
        p.setPen(QPen(Qt::black, 1));
        drawThresholdSector(p, thresholds_[currentObject_]);
    }

    // ── 采样点最后画（盖在扇环上面，避免黑色阈值扇环压住稀疏的采样点）──
    // 用逻辑系实心小圆 + 关抗锯齿：painter 有 0.75 缩放，1px 点缩放+抗锯齿后
    // 会淡成亚像素灰糊几乎不可见（黄色采样区小、点少时尤其明显）。
    p.setRenderHint(QPainter::Antialiasing, false);
    p.setPen(Qt::NoPen);
    p.setBrush(Qt::black);
    for (const QPointF& pt : samples_) {
        p.drawEllipse(pt, 1.2, 1.2);
    }
}

// ═══════════════════════════════════════════════════════════════
//  IntensityHistogramWidget
// ═══════════════════════════════════════════════════════════════

IntensityHistogramWidget::IntensityHistogramWidget(int w, int h, QWidget* parent)
    : QWidget(parent) {
    // 逻辑坐标：基线起点 x=10, y=60，横跨 255 像素，柱高截 60（275×70 逻辑系）
    setFixedSize(w, h);
}

void IntensityHistogramWidget::setHistogram(const std::array<int, 256>& counts) {
    counts_ = counts;
    update();
}

void IntensityHistogramWidget::setThreshold(int iMin, int iMax) {
    iMin_ = iMin;
    iMax_ = iMax;
    update();
}

void IntensityHistogramWidget::clearHistogram() {
    counts_.fill(0);
    update();
}

void IntensityHistogramWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    // 原 DrawLine()：白底 + 红色基线 (x=10..265, y=60)
    p.fillRect(rect(), Qt::white);
    // 逻辑坐标系固定 275×70，按控件实际尺寸缩放绘制
    p.scale(width() / 275.0, height() / 70.0);
    constexpr int x0 = 10, y0 = 60;
    p.setPen(QPen(Qt::red, 2));
    p.drawLine(x0, y0, x0 + 255, y0);

    // 原 DrawPoint()：蓝色计数柱，高度截 60
    p.setPen(QPen(Qt::blue, 2));
    for (int j = 0; j < 255; ++j) {
        int h = counts_[j];
        if (h <= 0) continue;
        if (h > 60) h = 60;
        p.drawLine(x0 + j, y0, x0 + j, y0 - h);
    }

    // 原 DrawThresholdLine()：绿色阈值竖线（高 20px）
    p.setPen(QPen(Qt::green, 2));
    p.drawLine(x0 + iMin_, y0, x0 + iMin_, y0 - 20);
    p.drawLine(x0 + iMax_, y0, x0 + iMax_, y0 - 20);
}

} // namespace fira::ui
