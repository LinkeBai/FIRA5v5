#pragma once
#include <functional>
#include "std13/Std13Runner.hpp"
/// @file FieldViewWidget.hpp
/// @brief 视频显示组件 — 机器人/球叠加渲染 + 颜色采样拖选
/// @date 2026-07-06
///
/// 替代原版 MFC CStatic + GDI 绘制。
/// 2026-07-08：新增颜色采样拖选（移植老版本 FIRADlg::OnLButtonDown/
/// OnMouseMove 的 m_Rect 橡皮筋机制，line 2385-2456）：颜色页激活时
/// （setSelectionEnabled(true)，对应原 pageColor.m_PropColor 判断），
/// 在画面上按住左键拖出红色矩形，松开后发 regionSelected（源图像坐标），
/// 供颜色页"放大"按钮取选区。

#include <QWidget>
#include <QImage>
#include <QPoint>
#include <QRect>
#include <QMouseEvent>
#include <opencv2/core.hpp>
#include "core/Types.hpp"

namespace fira::ui {

class FieldViewWidget : public QWidget {
    Q_OBJECT

public:
    explicit FieldViewWidget(QWidget* parent = nullptr);

    /// Set the raw camera image to display.
    void setFrame(const cv::Mat& bgrFrame);


    /// 启用/禁用颜色采样拖选（原 pageColor.m_PropColor 判断——只有
    /// 颜色页激活时主画面的拖动才是选区操作）。
    void setSelectionEnabled(bool enabled);
    void setPost1442Diagnostics(bool enabled) { post1442Diagnostics_ = enabled; }

    /// 标定叠加层（原 CPropBoundset 的十字准线 + 已记录点显示）。
    /// 标定页激活时显示；坐标为源图像坐标系。
    void setCalibVisible(bool visible);

    /// 标定场界叠加(2026-07-23): 把标定表认定的场地边界(源图像素多边形)画在
    /// 实时画面上——虚线框贴真墙=标定新鲜, 错位=相机动过该重标, 一眼定案。
    void setFieldBoundary(const QVector<QPointF>& srcPoly);
    /// 禁区/门区轮廓(源图像素, 由标定表反解); 空=退回逐帧仿射画法
    void setBoxPolys(const QVector<QPolygonF>& srcPolys);
    void setCalibOverlay(QPointF crosshairSrc, const QVector<QPointF>& pointsSrc);

public slots:
    /// Update the overlay with latest vision results.
    void updateOverlay(const VisionResult& result);

    /// 调试：设置每辆车(1-5)当前下发的左右轮指令，叠加显示在坐标下方。
    /// 传入策略/归位算出的 12 元数组，取下标 1-5。空数组表示清除。
    void setWheelCommands(const std::array<double, 6>& left,
                          const std::array<double, 6>& right, bool valid);

    /// 每辆车(1-5)当前角色编号，画面叠加显示；valid=false 时不画（未开始比赛）。
    void setRoles(const std::array<int, 6>& roles, bool valid);
    /// 角色编号→简短中文名(遥测/叠加共用)。原为 .cpp 文件级 static, 提为 public static。
    static QString roleShortName(int r);

    /// 队色跟随: 我方号圈用我方色, 对手圆点用对方色(默认 我黄/敌蓝)。
    /// 抽签换色时由主窗口「队色」单选同步调用(蓝队→我蓝/敌黄)。
    void setTeamColors(const QColor& mine, const QColor& opp);
    void setShotPreview(const fira::std13::Params& params,bool rightHalf);
    void beginActualRoute();
    void resetRoutePreview();
    void stopActualRoute() {traceActive_=false;update();}
    void setExpectedOrder(const QString& order);
    void setGoalLineHit(Vec2 world,double canonicalY,double seconds,bool crossed);
    void setShotProjection(std::function<QPointF(Vec2)> projection) {shotProjection_=std::move(projection);routeDirty_=true;update();}

    // ── 诊断叠加(2026-07-26, task#18): 目标箭头/禁区红线/区号/对手原型 ──
    /// 每车(1-5)角色目标点, 已由 MainWindow 反变换到【vision系cm】(index0未用)。
    /// leftHalf=真机常态; 仅左半场画禁区/门区红线(右半场几何在对侧, 跳过)。
    void setTargets(const std::array<Vec2, 6>& targetsVis, bool valid, bool leftHalf);
    void setZoneInfo(int zone, bool valid);        ///< 当前区号(1-11); valid=false 不显示
    void setOppArchetype(const QString& name, bool valid);  ///< 对手推断原型中文名

signals:
    /// 用户点击画面（非拖选模式）。坐标为**源图像坐标**
    /// （2026-07-08 起，此前为控件坐标但无任何消费者）——标定页
    /// 用它做十字准线的点击粗定位。
    void pixelClicked(QPoint sourcePos);

    /// 拖选完成（源图像坐标系）。对应老版本定格后的 m_Rect。
    void regionSelected(QRect sourceRect);

    /// 采色页单击画面某点（源图像坐标）→ 在该点采样一小块并自动设阈值。
    void sampleAtPixel(QPoint sourcePos);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    fira::std13::Params shotParams_;
    bool shotRightHalf_=false;
    std::function<QPointF(Vec2)> shotProjection_;
    void drawExpectedRoute(QPainter& p);
    bool traceActive_=false,routeDirty_=true,traceGap_=true;
    bool traceHasRun_=false;
    int traceRobot_=1;
    fira::std13::Params traceParams_;
    bool traceRightHalf_=false;
    QString expectedOrder_;
    Vec2 expectedBall_{};
    QPolygonF expectedRoutePixels_;
    QVector<QPolygonF> actualRoutePixels_;
    bool hasGoalLineHit_=false,goalLineCrossed_=false;
    Vec2 goalLineWorld_{};
    double goalLineY_=0,goalLineSeconds_=0;
    void drawFieldGrid(QPainter& p);
    void drawRobot(QPainter& p, Vec2 worldPos, double theta, int id,
                   const QColor& color);
    void drawBall(QPainter& p, Vec2 worldPos, bool visible);
    void rebuildDisplayImage();   ///< 全尺寸源帧 → 按控件尺寸预缩放显示图
    void drawIdleField(QPainter& p);   ///< 矢量待机球场(无帧时铺满现画)

    cv::Mat sourceMat_;      ///< 全尺寸源帧（1920×1200 BGR），仅 resize 时拿来重建
    QImage  displayImage_;   ///< 已缩放到控件尺寸的显示图，paintEvent 直接 blit（零变换）
    QVector<QPointF> fieldBoundary_;   ///< 标定场界(源图像素), 空=不画
    QVector<QPolygonF> boxPolys_;      ///< [0]大禁区 [1]门区(源图像素, 标定表反解)
    VisionResult overlay_;
    bool hasFrame_ = false;
    bool hasOverlay_ = false;
    QColor ourColor_{255, 255, 0};    ///< 我方号圈色(默认黄)
    QColor oppColor_{135, 206, 250};  ///< 对手圆点色(默认浅蓝, 与队色切换用同一蓝)

    // 调试：每辆车(1-5)当前轮速指令，叠加显示
    std::array<double, 6> cmdLeft_{};
    std::array<double, 6> cmdRight_{};
    bool hasCmds_ = false;
    std::array<int, 6> roles_{};
    bool hasRoles_ = false;
    // ── 诊断叠加(2026-07-26, task#18) ──
    std::array<Vec2, 6> targets_{};   ///< 车1-5角色目标点(已转 vision系cm), index0未用
    bool    hasTargets_ = false;
    bool    boxLeftHalf_ = true;      ///< 仅左半场画禁区/门区红线
    int     zoneNo_ = 0;
    bool    hasZone_ = false;
    QString oppArch_;
    bool    hasOppArch_ = false;
    // 真实运动矢量(2026-07-26 修: 原箭头接了阵型站位点=误导; 改画车真实逐帧位移(EMA平滑))
    std::array<Vec2, 6> prevWorld_{}; std::array<bool, 6> prevSeen_{};
    std::array<Vec2, 6> motionVec_{}; std::array<bool, 6> hasMotion_{};
    // vision系cm→源像素仿射: 每帧由本帧(vision世界,源像素)检测点对最小二乘拟合。
    //   u = wm_[0]*X + wm_[1]*Y + wm_[2];  v = wm_[3]*X + wm_[4]*Y + wm_[5]
    // 无标定/点<3/共线 → worldMapValid_=false, 相关叠加整体跳过(不画到错位)。
    double  wm_[6] = {};
    bool    worldMapValid_ = false;
    void    rebuildWorldMap();               ///< 从 overlay_ 的(vision世界,像素)点对拟合仿射
    QPointF worldCmToWidget(Vec2 cm) const;  ///< vision系cm→源像素(仿射)→控件坐标

    /// 当前显示图在控件中的绘制区域（等比居中，左上角坐标 + 尺寸）。
    QRect currentDisplayRect() const;

    // ── 颜色采样拖选状态（原 m_Rect 橡皮筋）──
    bool selectionEnabled_ = false;
    bool post1442Diagnostics_ = false;
    bool selecting_ = false;
    QRect rubberBand_;
    QSize sourceSize_;

    // ── 放大镜采色(2026-07-16 v2, 用户定稿交互): 固定小框跟随光标(选区实时进
    // 右侧放大区), 左键单击=锁定(去右侧安心采色), 右键=解锁继续跟随取下一个目标。
    // v1 滚轮缩放被否(最小框太大/交互傻/虚线丑)。仅采色选区模式(selectionEnabled_)生效。
    static constexpr int kLoupeSrc = 64;   // 框边长(源图像像素): 车色标≈24px, 64 含余量
    bool  loupeLocked_ = false;
    QRect loupeRect_;                      // 源图像坐标; null=未激活

    // ── 标定叠加层（十字准线 + 已记录点，源图像坐标）──
    bool calibVisible_ = false;
    QPointF calibCrosshair_{-1, -1};
    QVector<QPointF> calibPoints_;

    /// 源图像坐标 → 控件坐标（widgetToSource 的逆映射）。
    QPointF sourceToWidget(QPointF sourcePos) const;

    /// 控件坐标 → 源图像坐标。
    QPoint widgetToSource(QPoint widgetPos) const;

    // Transform: world coords → widget coords
    QPointF worldToWidget(Vec2 world) const;

    static constexpr double kFieldWidth  = 220.0;
    static constexpr double kFieldHeight = 180.0;
};

} // namespace fira::ui
