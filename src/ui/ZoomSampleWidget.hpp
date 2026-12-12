#pragma once
/// @file ZoomSampleWidget.hpp
/// @brief 颜色采样放大区 — 移植自老版本 CPropColor 的 Zoom Area
/// @date 2026-07-08
///
/// 对应老版本 CPropColor.cpp：
///   OnClickedBtnEnlarge()  line 111 — 把主画面选区等比放大到放大框
///   OnLButtonDown()        line 154 — 在放大框内点击收集多边形顶点（红点）
///   OnClickedBtnClean()    line 181 — 重绘放大区 + 清空已选点
///   ColorAnalyse() 的选区映射部分 line 605-610 — 放大框坐标 ÷ 缩放比例
///                                                映射回源图像坐标
///
/// 放大源与老版本一致：主画面（FieldViewWidget）上拖出的选区；
/// 没有选区时放大整帧。选区等比缩放到控件（小选区会被真正放大），
/// 居中显示；顶点保存为源图像坐标，控件尺寸变化时自动跟随。

#include <QWidget>
#include <QImage>
#include <QPoint>
#include <vector>
#include <opencv2/core.hpp>

namespace fira::ui {

class ZoomSampleWidget : public QWidget {
    Q_OBJECT
public:
    explicit ZoomSampleWidget(QWidget* parent = nullptr);

    /// 更新源图像（BGR）。对应老版本 Enlarge 按钮从主画面抓图。
    void setSourceFrame(const cv::Mat& bgr);

    /// 清空已选多边形顶点（原 OnClickedBtnClean）。
    void clearPoints();

    /// 已选顶点数。
    int pointCount() const { return static_cast<int>(points_.size()); }

    /// 把控件坐标的顶点映射回源图像坐标（原 ColorAnalyse line 605-610
    /// 的 LocalPoint / m_fZoomScale 换算）。
    std::vector<cv::Point> polygonInSource() const;

    /// 当前源图像（供采样分析读取像素）。
    const cv::Mat& sourceFrame() const { return source_; }

signals:
    void pointsChanged(int count);

protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent* ev) override;
    void resizeEvent(QResizeEvent*) override;

private:
    cv::Mat source_;                ///< BGR 源帧
    QImage display_;                ///< 缩放后的显示图（缓存，铺满控件）
    double scaleX_ = 1.0;           ///< 控件宽 / 源宽（x 方向像素比）
    double scaleY_ = 1.0;           ///< 控件高 / 源高（y 方向像素比）
    std::vector<cv::Point> points_; ///< 已选顶点（源图像坐标）

    void rebuildDisplay();
    QPoint sourceToWidget(const cv::Point& p) const;
};

} // namespace fira::ui
