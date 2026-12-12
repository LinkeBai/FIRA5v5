/// @file ZoomSampleWidget.cpp
/// @brief 颜色采样放大区实现（来源行号见 .hpp）
/// @date 2026-07-08
#include "ZoomSampleWidget.hpp"

#include <QPainter>
#include <QMouseEvent>
#include <opencv2/imgproc.hpp>
#include <algorithm>

namespace fira::ui {

ZoomSampleWidget::ZoomSampleWidget(QWidget* parent) : QWidget(parent) {
    setMinimumSize(160, 120);
    setCursor(Qt::CrossCursor);
}

void ZoomSampleWidget::setSourceFrame(const cv::Mat& bgr) {
    if (bgr.empty()) return;
    source_ = bgr.clone();
    rebuildDisplay();
    // 原 OnClickedBtnEnlarge() 结尾 PointCount=0：刷新放大区即清点
    points_.clear();
    emit pointsChanged(0);
    update();
}

void ZoomSampleWidget::rebuildDisplay() {
    if (source_.empty()) return;
    // 铺满整个放大框：宽高各自独立缩放（不保持长宽比，无黑边）。
    // 采样时 x/y 用各自比例映射回源坐标，形变不影响取色正确性。
    scaleX_ = static_cast<double>(width())  / source_.cols;
    scaleY_ = static_cast<double>(height()) / source_.rows;

    cv::Mat scaled;
    // 放大用最近邻——像素块清晰、颜色不被插值混合；缩小用面积平均
    int interp = (scaleX_ >= 1.0 && scaleY_ >= 1.0) ? cv::INTER_NEAREST
                                                    : cv::INTER_AREA;
    cv::resize(source_, scaled, cv::Size(width(), height()), 0, 0, interp);
    display_ = QImage(scaled.data, scaled.cols, scaled.rows,
                      static_cast<int>(scaled.step), QImage::Format_BGR888).copy();
}

void ZoomSampleWidget::resizeEvent(QResizeEvent*) {
    rebuildDisplay();   // 顶点存的是源坐标，重建缩放后自动跟随
    update();
}

QPoint ZoomSampleWidget::sourceToWidget(const cv::Point& p) const {
    return {static_cast<int>(p.x * scaleX_),
            static_cast<int>(p.y * scaleY_)};
}

void ZoomSampleWidget::clearPoints() {
    points_.clear();
    emit pointsChanged(0);
    update();
}

std::vector<cv::Point> ZoomSampleWidget::polygonInSource() const {
    // 顶点本身就按源图像坐标保存（点击时已做 ÷zoomScale 映射）
    return points_;
}

void ZoomSampleWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.fillRect(rect(), QColor(40, 40, 40));
    if (!display_.isNull()) {
        p.drawImage(0, 0, display_);
    } else {
        p.setPen(Qt::gray);
        p.drawText(rect(), Qt::AlignCenter, QStringLiteral("无图像\n（先开始采集）"));
    }
    // 原 OnLButtonDown() line 171：红色 3×3 顶点标记
    for (const cv::Point& pt : points_) {
        QPoint w = sourceToWidget(pt);
        p.fillRect(w.x() - 1, w.y() - 1, 3, 3, Qt::red);
    }
    // 顶点之间连线预览（老版本没有，纯视觉辅助，不影响采样语义）
    if (points_.size() >= 2) {
        p.setPen(QPen(QColor(255, 0, 0, 128), 1, Qt::DashLine));
        for (size_t i = 1; i < points_.size(); ++i) {
            p.drawLine(sourceToWidget(points_[i - 1]), sourceToWidget(points_[i]));
        }
    }
}

void ZoomSampleWidget::mousePressEvent(QMouseEvent* ev) {
    if (ev->button() != Qt::LeftButton || display_.isNull() || source_.empty()) return;
    if (scaleX_ <= 0.0 || scaleY_ <= 0.0) return;  // widget 尚未显示（尺寸为 0）
    // 图像铺满整个控件，直接按 x/y 各自比例映射回源坐标
    QPoint pos = ev->pos();
    if (pos.x() < 0 || pos.y() < 0 ||
        pos.x() >= display_.width() || pos.y() >= display_.height()) return;
    points_.emplace_back(
        std::min(static_cast<int>(pos.x() / scaleX_), source_.cols - 1),
        std::min(static_cast<int>(pos.y() / scaleY_), source_.rows - 1));
    emit pointsChanged(pointCount());
    update();
}

} // namespace fira::ui
