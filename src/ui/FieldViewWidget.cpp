/// @file FieldViewWidget.cpp
/// @brief 视频显示组件 — 机器人/球叠加渲染 + 颜色采样拖选
/// @date 2026-07-06
///
/// 2026-07-08 性能优化：在 setFrame 里把 1920×1200 源帧预缩放到
///   显示尺寸一次，paintEvent 只做无变换 QPainter::drawImage（blit），
///   避免 25fps 下每帧现场缩放大图。源帧仅在窗口 resize 时拿来
///   重建缩放图，不参与每帧绘制。

#include "FieldViewWidget.hpp"
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace fira::ui {

// 世界坐标显示文本(2026-07-21 二版): 烘焙契约把场外像素精确钳到场界(np.clip,
// 边界值逐位=0/220/180), "场外"只认**钳制签名**(距边 <0.2cm)——一版 1.5cm
// 阈值把门线附近的守门员/压线车全误标了(用户实锤)。豁免球门口: x 压在门线
// 但 y 在门宽带(65-115)内 = 车冲进球门, 属比赛行为, 照常显示坐标。
static QString worldCoordText(double x, double y) {
    const bool onEdgeX = x < 0.2 || x > 219.8;
    const bool onEdgeY = y < 0.2 || y > 179.8;
    const bool goalMouth = onEdgeX && !onEdgeY && y > 65.0 && y < 115.0;
    if ((onEdgeX || onEdgeY) && !goalMouth)
        return QStringLiteral("场外");
    return QStringLiteral("(%1, %2)").arg(x, 0, 'f', 1).arg(y, 0, 'f', 1);
}

// 等比居中矩形（信箱式留黑边）
static QRect calcDisplayRect(QSize img, QSize widget) {
    if (img.isEmpty() || widget.isEmpty()) return {};
    double sx = static_cast<double>(widget.width())  / img.width();
    double sy = static_cast<double>(widget.height()) / img.height();
    double s  = std::min(sx, sy);
    int dw = static_cast<int>(img.width()  * s);
    int dh = static_cast<int>(img.height() * s);
    return {(widget.width() - dw) / 2, (widget.height() - dh) / 2, dw, dh};
}

// ── 构造 ──────────────────────────────────────────────────

FieldViewWidget::FieldViewWidget(QWidget* parent) : QWidget(parent) {
    setMinimumSize(400, 300);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setMouseTracking(true);
    setAttribute(Qt::WA_OpaquePaintEvent, true);  // 省掉清背景开销
}

// ── setFrame：存全尺寸源帧 + 预缩放 displayImage_ ─────────

void FieldViewWidget::setFrame(const cv::Mat& bgrFrame) {
    if (bgrFrame.empty()) return;

    sourceSize_ = QSize(bgrFrame.cols, bgrFrame.rows);

    // 全尺寸源帧（resize 时拿来重建缩放图）
    sourceMat_ = bgrFrame.clone();
    rebuildDisplayImage();
    hasFrame_ = true;
    update();
}

void FieldViewWidget::rebuildDisplayImage() {
    if (sourceMat_.empty()) return;
    QRect dr = calcDisplayRect(sourceSize_, size());
    if (dr.isEmpty()) return;
    // 预缩放到显示尺寸 — 每帧一次，paintEvent 不再做变换。
    // 用 cv::resize 而不是 QImage::scaled：Debug 版 Qt DLL 无优化，
    // scaled 全帧缩放明显拖慢；OpenCV 的 resize 走内置加速内核。
    cv::Mat small;
    cv::resize(sourceMat_, small, cv::Size(dr.width(), dr.height()),
               0, 0, cv::INTER_NEAREST);
    displayImage_ = QImage(small.data, small.cols, small.rows,
                           static_cast<int>(small.step),
                           QImage::Format_BGR888).copy();
}

void FieldViewWidget::setBoxPolys(const QVector<QPolygonF>& srcPolys) {
    boxPolys_ = srcPolys;
    update();
}

void FieldViewWidget::setFieldBoundary(const QVector<QPointF>& srcPoly) {
    fieldBoundary_ = srcPoly;
    update();
}

void FieldViewWidget::resizeEvent(QResizeEvent* e) {
    QWidget::resizeEvent(e);
    rebuildDisplayImage();  // 窗口大小变了，重新缩放
    update();
}

// ── updateOverlay ──────────────────────────────────────────

void FieldViewWidget::updateOverlay(const VisionResult& result) {
    overlay_    = result;
    hasOverlay_ = true;
    if(traceActive_) {
        bool seen=false;
        for(int i=0;i<result.numOurRobots;++i)if(result.robotIDs[i]+1==traceRobot_){
            seen=true;const auto px=result.ourRobotsPixel[i];
            if(traceGap_ || actualRoutePixels_.isEmpty())actualRoutePixels_.append(QPolygonF{});
            auto& segment=actualRoutePixels_.last();QPointF point(px.x,px.y);
            if(segment.isEmpty() || QLineF(segment.last(),point).length()>.8)segment.append(point);
            traceGap_=false;break;
        }
        if(!seen)traceGap_=true;
    }
    rebuildWorldMap();   // 诊断叠加(运动箭头/禁区线)所需 vision世界cm→像素仿射
    // 真实运动矢量(按车号, 上帧→本帧世界位移, EMA平滑): 绿箭头画"车真往哪走"
    std::array<Vec2, 6> cur{}; std::array<bool, 6> seen{};
    for (int i = 0; i < result.numOurRobots; ++i) {
        int c = result.robotIDs[i] + 1;
        if (c >= 1 && c <= 5) { cur[c] = {result.ourRobots[i].x, result.ourRobots[i].y}; seen[c] = true; }
    }
    for (int c = 1; c <= 5; ++c) {
        if (prevSeen_[c] && seen[c]) {
            Vec2 d{cur[c].x - prevWorld_[c].x, cur[c].y - prevWorld_[c].y};
            motionVec_[c] = hasMotion_[c]
                ? Vec2{0.55 * motionVec_[c].x + 0.45 * d.x, 0.55 * motionVec_[c].y + 0.45 * d.y} : d;
            hasMotion_[c] = true;
        } else hasMotion_[c] = false;
    }
    prevWorld_ = cur; prevSeen_ = seen;
    update();
}

void FieldViewWidget::setWheelCommands(const std::array<double, 6>& left,
                                       const std::array<double, 6>& right,
                                       bool valid) {
    cmdLeft_  = left;
    cmdRight_ = right;
    hasCmds_  = valid;
}

void FieldViewWidget::setRoles(const std::array<int, 6>& roles, bool valid) {
    roles_ = roles;
    hasRoles_ = valid;
}
void FieldViewWidget::setTargets(const std::array<Vec2, 6>& t, bool valid, bool leftHalf) {
    targets_ = t; hasTargets_ = valid; boxLeftHalf_ = leftHalf;
}
void FieldViewWidget::setZoneInfo(int zone, bool valid) { zoneNo_ = zone; hasZone_ = valid; }
void FieldViewWidget::setOppArchetype(const QString& name, bool valid) { oppArch_ = name; hasOppArch_ = valid; }

void FieldViewWidget::setTeamColors(const QColor& mine, const QColor& opp) {
    ourColor_ = mine;
    oppColor_ = opp;
    update();
}

void FieldViewWidget::setShotPreview(const fira::std13::Params& params,bool rightHalf) {
    if(params.selected!=shotParams_.selected)resetRoutePreview();
    if(params.selected!=shotParams_.selected || params.clockOverride!=shotParams_.clockOverride ||
       params.r2!=shotParams_.r2 || params.smallRadius!=shotParams_.smallRadius || rightHalf!=shotRightHalf_)routeDirty_=true;
    shotParams_=params;shotRightHalf_=rightHalf;update();
}

void FieldViewWidget::resetRoutePreview() {
    actualRoutePixels_.clear();expectedRoutePixels_.clear();expectedOrder_.clear();
    hasGoalLineHit_=false;traceHasRun_=false;traceActive_=false;traceGap_=true;routeDirty_=true;update();
}

void FieldViewWidget::beginActualRoute() {
    hasGoalLineHit_=false;
    actualRoutePixels_.clear();expectedOrder_.clear();expectedRoutePixels_.clear();
    traceRobot_=shotParams_.robotNo;traceParams_=shotParams_;traceRightHalf_=shotRightHalf_;
    traceActive_=true;traceHasRun_=true;traceGap_=true;routeDirty_=true;update();
}
void FieldViewWidget::setExpectedOrder(const QString& order) {
    if(!order.isEmpty() && expectedOrder_!=order){expectedOrder_=order;routeDirty_=true;}
}
void FieldViewWidget::setGoalLineHit(Vec2 world,double y,double seconds,bool crossed) {
    goalLineWorld_=world;goalLineY_=y;goalLineSeconds_=seconds;goalLineCrossed_=crossed;hasGoalLineHit_=true;update();
}

void FieldViewWidget::drawExpectedRoute(QPainter& painter) {
    if(!shotProjection_ || !hasFrame_)return;
    const auto& parameters=traceHasRun_?traceParams_:shotParams_;
    const bool right=traceHasRun_?traceRightHalf_:shotRightHalf_;
    const auto visionWorld=[&](Vec2 point){return right?Vec2{220-point.x,point.y}:Vec2{point.x,180-point.y};};
    if(hasOverlay_ && overlay_.ballVisible){
        const Vec2 currentBall=right?Vec2{220-overlay_.ball.x,overlay_.ball.y}:Vec2{overlay_.ball.x,180-overlay_.ball.y};
        const Vec2 ball=traceHasRun_ && !expectedRoutePixels_.isEmpty()?expectedBall_:currentBall;
        if(!traceHasRun_ && std::hypot(ball.x-expectedBall_.x,ball.y-expectedBall_.y)>1)routeDirty_=true;
        if(routeDirty_){
            expectedBall_=ball;expectedRoutePixels_.clear();
            const auto plan=fira::std13::planRoute(parameters.selected,37.5,90,ball.x,ball.y);
            auto order=plan.order;
            if(traceHasRun_ && expectedOrder_.size()==7){order.clear();for(QChar letter:expectedOrder_)order.push_back(letter.unicode()-'A');}
            if(plan.valid && order.size()==7){
                Vec2 previous{37.5,90};int previousDirection=1;
                const auto append=[&](Vec2 point){expectedRoutePixels_.append(shotProjection_(visionWorld(point)));};
                append(previous);
                const double radius=parameters.smallRadius?parameters.r2:12;
                for(int n=0;n<7;++n){
                    const int id=order[n];Vec2 center{fira::std13::kPointX[id],fira::std13::kPointY[id]};
                    Vec2 prior=n?Vec2{fira::std13::kPointX[order[n-1]],fira::std13::kPointY[order[n-1]]}:Vec2{37.5,90};
                    Vec2 next=n<6?Vec2{fira::std13::kPointX[order[n+1]],fira::std13::kPointY[order[n+1]]}:ball;
                    const double cross=(center.x-prior.x)*(next.y-center.y)-(center.y-prior.y)*(next.x-center.x);
                    int direction=parameters.clockOverride[n+1];
                    if(!direction)direction=cross>0?1:cross<0?-1:n?-previousDirection:1;
                    previousDirection=direction;
                    double angle=atan2(previous.y-center.y,previous.x-center.x);
                    for(int k=0;k<=60;++k){double a=angle+direction*2*3.141592653589793*k/60;append({center.x+radius*cos(a),center.y+radius*sin(a)});}
                    previous={center.x+radius*cos(angle),center.y+radius*sin(angle)};
                }
                const double goalY=90;
                double dx=220-ball.x,dy=goalY-ball.y,d=std::hypot(dx,dy);
                if(d>1){append({ball.x-10*dx/d,ball.y-10*dy/d});append(ball);append({220,goalY});}
            }
            routeDirty_=false;
        }
    }
    painter.save();painter.setRenderHint(QPainter::Antialiasing);painter.setBrush(Qt::NoBrush);
    if(expectedRoutePixels_.size()>1){
        QPolygonF display;for(auto point:expectedRoutePixels_)display.append(sourceToWidget(point));
        painter.setPen(QPen(QColor(80,215,255),2,Qt::DashLine));painter.drawPolyline(display);
    }
    painter.setPen(QPen(QColor(80,255,120),2.5));
    for(const auto& segment:actualRoutePixels_){QPolygonF display;for(auto point:segment)display.append(sourceToWidget(point));if(display.size()>1)painter.drawPolyline(display);}
    if(hasGoalLineHit_){
        QPointF hit=sourceToWidget(shotProjection_(goalLineWorld_));
        painter.setPen(QPen(QColor(255,80,210),3));painter.setBrush(Qt::NoBrush);painter.drawEllipse(hit,9,9);
        painter.drawLine(hit-QPointF(12,0),hit+QPointF(12,0));painter.drawLine(hit-QPointF(0,12),hit+QPointF(0,12));
        painter.drawText(hit+QPointF(-170,-18),QStringLiteral("%1 y=%2cm · %3s").arg(goalLineCrossed_?QStringLiteral("越门线"):QStringLiteral("到门线")).arg(goalLineY_,0,'f',1).arg(goalLineSeconds_,0,'f',2));
    }
    painter.setPen(Qt::white);painter.drawText(12,height()-14,QStringLiteral("青色虚线：选点预计路线（理想绕圆）  绿色实线：本场视觉实测轨迹"));painter.restore();
}

// 角色编号 → 简短中文名（画面叠加用；对照 RoleExecutor case 号）。未列出的回落 [号]。
QString FieldViewWidget::roleShortName(int r) {
    switch (r) {
    case 0:  return QStringLiteral("静止");
    case 1:  return QStringLiteral("边推球");
    case 2:  return QStringLiteral("撞墙射");
    case 3:  return QStringLiteral("扫球");
    case 4:  return QStringLiteral("后卫");
    case 5:  return QStringLiteral("上垂防");
    case 6:  return QStringLiteral("下垂防");
    case 7:  return QStringLiteral("上跟球");
    case 8:  return QStringLiteral("下跟球");
    case 9:  return QStringLiteral("上挡球");
    case 10: return QStringLiteral("下挡球");
    case 11: return QStringLiteral("直冲射");
    case 12: return QStringLiteral("守门");
    case 13: return QStringLiteral("上协助");
    case 14: return QStringLiteral("下协助");
    case 15: return QStringLiteral("上护球");
    case 16: return QStringLiteral("下护球");
    case 17: case 18: case 19: case 25: return QStringLiteral("定点防");
    case 20: return QStringLiteral("上小垂");
    case 21: return QStringLiteral("下小垂");
    case 22: return QStringLiteral("下垂防");
    case 23: case 24: return QStringLiteral("辅助防");
    case 26: return QStringLiteral("扫球");
    case 27: return QStringLiteral("上垂防");
    case 28: case 29: return QStringLiteral("角球等");
    case 30: return QStringLiteral("上斜射");
    case 31: return QStringLiteral("下斜射");
    case 32: return QStringLiteral("后卫");
    case 33: return QStringLiteral("助后卫");
    case 38: return QStringLiteral("中场追");
    case 47: return QStringLiteral("上区跟");
    case 48: return QStringLiteral("下区跟");
    case 50: return QStringLiteral("门前站");
    case 60: return QStringLiteral("全场助");
    case 61: return QStringLiteral("中前卫");
    case 62: case 63: return QStringLiteral("协防");
    case 66: return QStringLiteral("上协冲");
    case 67: return QStringLiteral("下协冲");
    case 68: return QStringLiteral("全场射");
    default: return QStringLiteral("[%1]").arg(r);
    }
}

// ── paintEvent：纯 blit，零变换，零缓存分配 ────────────────

void FieldViewWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    // 视频层不开启反锯齿——纯 blit 用不上；
    // 机器人圆圈/文字/标定覆盖层在各自绘制前局部开启。

    // 层 1：视频 — 纯 blit，无反锯齿；无帧时矢量现画待机球场(任意尺寸清晰铺满)
    if (hasFrame_ && !displayImage_.isNull()) {
        p.fillRect(rect(), Qt::black);
        p.drawImage(currentDisplayRect().topLeft(), displayImage_);
        // 标定场界叠加: 青色虚线框=标定表认定的场地边界。贴真墙=标定新鲜;
        // 错位=相机动过, 点一键标定重标(2026-07-23 过期标定实锤后新增)。
        if (fieldBoundary_.size() >= 3) {
            p.setRenderHint(QPainter::Antialiasing, true);
            QPen bp(QColor(0, 230, 230, 180), 2, Qt::DashLine);
            p.setPen(bp);
            p.setBrush(Qt::NoBrush);
            QPolygonF poly;
            for (const QPointF& s : fieldBoundary_) poly << sourceToWidget(s);
            p.drawPolygon(poly);
        }
    } else {
        drawIdleField(p);
    }

    // 层 2b：在原视频图上直接标注已识别到的车号（像素坐标，不依赖标定）
    // （原"世界坐标"叠加层已移除——它在未标定时把车/球画到错误位置，与下面的
    //  像素标注重复，产生"多余的黄点/橙点"。需要在场地示意图里看战术再另行恢复。）
    // ——把编号画在画面里那辆车的实际位置上，采色后一眼看清认到了几号。
    if (hasOverlay_ && hasFrame_) {
        p.setRenderHint(QPainter::Antialiasing, true);
        // Sampling mode exposes rejected candidates as well as recognized robots.
        if (selectionEnabled_ && post1442Diagnostics_) {
            p.save();
            p.setFont(QFont(QStringLiteral("Microsoft YaHei"), 9));
            p.setPen(Qt::yellow);
            p.drawText(12, 22, QStringLiteral("视觉诊断：%1 | 队标 %2 | 车辆 %3")
                .arg(overlay_.visionDenseScan ? QStringLiteral("完整扫描") : QStringLiteral("快速扫描"))
                .arg(overlay_.numTeamBlobs).arg(overlay_.numOurRobots));
            for (int b = 0; b < overlay_.numTeamBlobs; ++b) {
                QPolygonF box;
                for (const auto& v : overlay_.teamBoxPx[b]) box << sourceToWidget(QPointF(v.x, v.y));
                p.setBrush(Qt::NoBrush); p.setPen(QPen(Qt::yellow, 1)); p.drawPolygon(box);
                for (int k = 0; k < 4; ++k) {
                    const auto& v = overlay_.teamRefPx[b][k];
                    const QPointF q = sourceToWidget(QPointF(v.x, v.y));
                    const int c = overlay_.teamPointColor[b][k];
                    p.setBrush(c == 1 ? Qt::magenta : c == 2 ? Qt::green : c == 0 ? Qt::black : Qt::red);
                    p.setPen(Qt::white); p.drawEllipse(q, 3, 3);
                    p.drawText(q + QPointF(4, -3), QString::number(k));
                }
                const int id = overlay_.teamDecode[b];
                QString label = id == -1 ? QStringLiteral("拒绝：黑条侧不明确") :
                                id == -2 ? QStringLiteral("拒绝：色点编码失败") : QStringLiteral("已解码 %1 号").arg(id + 1);
                if (id >= 0) {
                    bool accepted = false;
                    for (int n = 0; n < overlay_.numOurRobots; ++n)
                        accepted |= overlay_.robotIDs[n] == id &&
                            overlay_.ourRobotsPixel[n].distTo(overlay_.teamCenterPx[b]) < 2.0;
                    if (!accepted) label += QStringLiteral("，被后续过滤");
                }
                const auto& c = overlay_.teamCenterPx[b];
                const QPointF q = sourceToWidget(QPointF(c.x, c.y)) + QPointF(24, 30);
                p.setPen(Qt::black); p.drawText(q + QPointF(1, 1), label);
                p.setPen(Qt::yellow); p.drawText(q, label);
            }
            p.restore();
        }
        // ── 诊断叠加·禁区红线 + 目标箭头(task#18): 经本帧仿射把 vision系cm 对齐像素;
        //    worldMapValid_=false 整体跳过, 绝不画到错位。纯观测。──
        // 禁区框优先用标定表反解的轮廓(2026-09-22): 逐帧仿射只靠当帧识别到的 3-5 个
        // 目标拟合, 目标少/近共线时病态, 禁区被画成斜切平行四边形(真机实锤)。
        if (boxLeftHalf_ && boxPolys_.size() == 2) {
            const QColor cols[2] = {QColor(255,60,60,220), QColor(255,140,0,230)};
            for (int b = 0; b < 2; ++b) {
                QPolygonF poly;
                for (const QPointF& s : boxPolys_[b]) poly << sourceToWidget(s);
                p.setPen(QPen(cols[b], 2)); p.setBrush(Qt::NoBrush); p.drawPolyline(poly);
            }
        }
        if (worldMapValid_) {
            if (boxLeftHalf_ && boxPolys_.size() != 2) {
                auto drawWorldRect = [&](double x0,double x1,double y0,double y1,QColor col,int wdt){
                    QPolygonF poly;
                    poly << worldCmToWidget({x0,y0}) << worldCmToWidget({x1,y0})
                         << worldCmToWidget({x1,y1}) << worldCmToWidget({x0,y1});
                    p.setPen(QPen(col,wdt)); p.setBrush(Qt::NoBrush); p.drawPolygon(poly);
                };
                drawWorldRect(0,35,50,130, QColor(255,60,60,220), 2);  // 大禁区
                drawWorldRect(0,15,65,115, QColor(255,140,0,230), 2);  // 门区
            }
            {   // 真实运动矢量绿箭头(2026-07-26 修: 原接阵型站位点=误导; 改画车真逐帧位移×放大).
                for (int i = 0; i < overlay_.numOurRobots; ++i) {
                    int carNo = overlay_.robotIDs[i] + 1;
                    if (carNo < 1 || carNo > 5 || !hasMotion_[carNo]) continue;
                    double ml = std::hypot(motionVec_[carNo].x, motionVec_[carNo].y);
                    if (ml < 0.25) continue;                                 // 几乎不动不画
                    Vec2 w{overlay_.ourRobots[i].x, overlay_.ourRobots[i].y};
                    Vec2 tip{w.x + motionVec_[carNo].x * 16.0, w.y + motionVec_[carNo].y * 16.0};
                    QPointF s = worldCmToWidget(w), e = worldCmToWidget(tip);
                    double dx = e.x()-s.x(), dy = e.y()-s.y(), L = std::hypot(dx,dy);
                    if (L < 5.0) continue;
                    p.setPen(QPen(QColor(0,235,120,210),2)); p.setBrush(Qt::NoBrush); p.drawLine(s,e);
                    double ux=dx/L, uy=dy/L, ah=9.0, aw=5.0;
                    QPointF w1(e.x()-ah*ux+aw*(-uy), e.y()-ah*uy+aw*ux);
                    QPointF w2(e.x()-ah*ux-aw*(-uy), e.y()-ah*uy-aw*ux);
                    QPolygonF head; head << e << w1 << w2;
                    p.setPen(Qt::NoPen); p.setBrush(QColor(0,235,120,210)); p.drawPolygon(head);
                }
            }
        }
        if (hasZone_) {   // 区号 HUD(左上角常驻, 纯标量, 不依赖世界映射)
            static const char* kZone[] = {"","上边","下边","右上角","右下角","左上角","左下角","后场","中场","前场","左区","右区"};
            QString zt = QStringLiteral("区%1 %2").arg(zoneNo_)
                .arg((zoneNo_>=1&&zoneNo_<=11)?QString::fromUtf8(kZone[zoneNo_]):QString());
            QFont zf=p.font(); zf.setPointSize(11); zf.setBold(true); p.setFont(zf);
            int tw = p.fontMetrics().horizontalAdvance(zt);
            p.setPen(Qt::NoPen); p.setBrush(QColor(0,0,0,150)); p.drawRect(QRectF(6,6,tw+12,22));
            p.setPen(QColor(120,230,255)); p.drawText(QRectF(10,6,tw+8,22), Qt::AlignVCenter|Qt::AlignLeft, zt);
        }
        QFont f = p.font(); f.setPointSize(13); f.setBold(true); p.setFont(f);
        for (int i = 0; i < overlay_.numOurRobots; ++i) {
            const Vec2& px = overlay_.ourRobotsPixel[i];
            if (px.x < 0) continue;                       // 无效像素坐标跳过
            QPointF w = sourceToWidget(QPointF(px.x, px.y));
            // 朝向三角：画在号圈外围，尖端指向车头。theta 为图像像素坐标系
            // 角度（y 向下），sourceToWidget 等比缩放不改变角度，可直接用。
            const double th = overlay_.ourRobots[i].theta;
            const double dx = std::cos(th), dy = std::sin(th);
            const double px_ = -dy, py_ = dx;             // 垂直方向（三角底边）
            const double rC = 12.0, gap = 2.0, len = 11.0, halfW = 7.0;
            QPointF tip(w.x() + (rC + gap + len) * dx, w.y() + (rC + gap + len) * dy);
            QPointF b1(w.x() + (rC + gap) * dx + halfW * px_,
                       w.y() + (rC + gap) * dy + halfW * py_);
            QPointF b2(w.x() + (rC + gap) * dx - halfW * px_,
                       w.y() + (rC + gap) * dy - halfW * py_);
            QPolygonF tri; tri << tip << b1 << b2;
            p.setPen(QPen(Qt::black, 1));
            p.setBrush(QColor(255, 40, 40, 230));         // 醒目红三角
            p.drawPolygon(tri);
            p.setPen(QPen(Qt::black, 2));
            QColor mine = ourColor_; mine.setAlpha(210);  // 号圈=我方队色(默认黄)
            p.setBrush(mine);
            p.drawEllipse(w, 12, 12);
            // 号字颜色按底色感知亮度(rec.601 luma)选黑/白: 黄底黑字/蓝底白字。
            // (不能用 QColor::lightness——纯黄的 HSL 亮度恰=50%, 会误配白字)
            const int luma = (299 * ourColor_.red() + 587 * ourColor_.green()
                              + 114 * ourColor_.blue()) / 1000;
            p.setPen(luma > 150 ? Qt::black : Qt::white);
            p.drawText(QRectF(w.x() - 12, w.y() - 11, 24, 22),
                       Qt::AlignCenter,
                       QString::number(overlay_.robotIDs[i] + 1));
            // 世界厘米坐标（用于验证标定：把车放到已知点，看这里是否对得上）。
            // ourRobots[i] 已经过 pixelToWorld，单位 cm。
            QFont cf = p.font(); int oldSz = cf.pointSize();
            cf.setPointSize(9); cf.setBold(true); p.setFont(cf);
            QString coordText = worldCoordText(overlay_.ourRobots[i].x,
                                               overlay_.ourRobots[i].y);
            QRectF coordRect(w.x() - 40, w.y() + 13, 80, 15);
            // 深色描边 + 亮色文字，任何背景下都清晰
            p.setPen(QColor(0, 0, 0, 200));
            for (int ddx = -1; ddx <= 1; ++ddx)
                for (int ddy = -1; ddy <= 1; ++ddy)
                    if (ddx || ddy)
                        p.drawText(coordRect.translated(ddx, ddy),
                                   Qt::AlignCenter, coordText);
            p.setPen(QColor(0, 255, 90));   // 亮绿
            p.drawText(coordRect, Qt::AlignCenter, coordText);

            // 轮速指令 (L,R)：调试归位/策略——看这辆车实际被下发的指令是否为 0
            int carNo = overlay_.robotIDs[i] + 1;   // 1-5
            if (hasCmds_ && carNo >= 1 && carNo <= 5) {
                QString cmdText = QStringLiteral("L%1 R%2")
                                      .arg(cmdLeft_[carNo], 0, 'f', 0)
                                      .arg(cmdRight_[carNo], 0, 'f', 0);
                QRectF cmdRect(w.x() - 40, w.y() + 28, 80, 15);
                p.setPen(QColor(0, 0, 0, 200));
                for (int ddx = -1; ddx <= 1; ++ddx)
                    for (int ddy = -1; ddy <= 1; ++ddy)
                        if (ddx || ddy)
                            p.drawText(cmdRect.translated(ddx, ddy),
                                       Qt::AlignCenter, cmdText);
                p.setPen(QColor(255, 210, 0));   // 亮黄
                p.drawText(cmdRect, Qt::AlignCenter, cmdText);
            }

            // 角色分配：R<号> <中文名>，紧接轮速行下方（描边+亮青，任何背景清晰）
            if (hasRoles_ && carNo >= 1 && carNo <= 5) {
                QString roleText = QStringLiteral("R%1 %2")
                                       .arg(roles_[carNo])
                                       .arg(roleShortName(roles_[carNo]));
                QRectF roleRect(w.x() - 45, w.y() + 43, 90, 15);
                p.setPen(QColor(0, 0, 0, 200));
                for (int ddx = -1; ddx <= 1; ++ddx)
                    for (int ddy = -1; ddy <= 1; ++ddy)
                        if (ddx || ddy)
                            p.drawText(roleRect.translated(ddx, ddy),
                                       Qt::AlignCenter, roleText);
                p.setPen(QColor(80, 230, 255));   // 亮青
                p.drawText(roleRect, Qt::AlignCenter, roleText);
            }
            cf.setPointSize(oldSz); cf.setBold(true); p.setFont(cf);
        }

        // 对手: 对方色圆点+世界坐标(采过 OPP 主色后即可见)。
        // 2026-07-20: 对手编号解码支线上线(对方色标与我方同编码方式)——解出号的
        // 对手额外画编号+朝向线; 没解出的仍是光板圆点(不标号防误导)。
        for (int i = 0; i < overlay_.numOpponentsRaw; ++i) {
            const Vec2& px = overlay_.opponentsPixel[i];
            if (px.x < 0) continue;
            QPointF w = sourceToWidget(QPointF(px.x, px.y));
            QColor oc = oppColor_; oc.setAlpha(200);
            p.setPen(QPen(QColor(120, 0, 40), 2));   // 深酒红边框(2026-07-20: 白色不显眼)
            p.setBrush(oc);
            p.drawEllipse(w, 12, 12);
            QFont of = p.font(); int oOld = of.pointSize();
            of.setPointSize(9); of.setBold(true); p.setFont(of);
            QString oCoord = worldCoordText(overlay_.opponentsRawWorld[i].x,
                                            overlay_.opponentsRawWorld[i].y);
            QRectF oRect(w.x() - 40, w.y() + 13, 80, 15);
            p.setPen(QColor(0, 0, 0, 200));
            for (int ddx = -1; ddx <= 1; ++ddx)
                for (int ddy = -1; ddy <= 1; ++ddy)
                    if (ddx || ddy)
                        p.drawText(oRect.translated(ddx, ddy), Qt::AlignCenter, oCoord);
            p.setPen(oppColor_.lighter(140));
            p.drawText(oRect, Qt::AlignCenter, oCoord);
            of.setPointSize(oOld); p.setFont(of);
        }
        // 诊断·对手推断原型: 标在第一辆对手车旁(全队同一 archetype, 标一次防刷屏)。
        if (hasOppArch_ && !oppArch_.isEmpty() && overlay_.numOpponentsRaw > 0
            && overlay_.opponentsPixel[0].x >= 0) {
            QPointF w = sourceToWidget(QPointF(overlay_.opponentsPixel[0].x, overlay_.opponentsPixel[0].y));
            QFont af=p.font(); af.setPointSize(10); af.setBold(true); p.setFont(af);
            QString tag = QStringLiteral("对手:%1").arg(oppArch_);
            QRectF ar(w.x()-50, w.y()-32, 100, 16);
            p.setPen(QColor(0,0,0,200));
            for (int ddx=-1; ddx<=1; ++ddx) for (int ddy=-1; ddy<=1; ++ddy)
                if (ddx||ddy) p.drawText(ar.translated(ddx,ddy), Qt::AlignCenter, tag);
            p.setPen(QColor(255,120,120)); p.drawText(ar, Qt::AlignCenter, tag);
        }
        // 场外被剔除的我方车(2026-07-23): 灰显——现场能看见"系统认到了它,
        // 但按坐标判在场外不进策略", 不再与"没检出"混淆。
        for (int i = 0; i < overlay_.numOurExcluded; ++i) {
            const Vec2& px = overlay_.ourExcludedPixel[i];
            if (px.x < 0) continue;
            QPointF w = sourceToWidget(QPointF(px.x, px.y));
            p.setPen(QPen(Qt::black, 2));
            p.setBrush(QColor(150, 150, 150, 180));   // 灰圈=被判场外
            p.drawEllipse(w, 12, 12);
            p.setPen(Qt::white);
            p.drawText(QRectF(w.x() - 12, w.y() - 11, 24, 22), Qt::AlignCenter,
                       QString::number(overlay_.ourExcludedIDs[i] + 1));
            QFont xf = p.font(); int xOld = xf.pointSize();
            xf.setPointSize(9); xf.setBold(true); p.setFont(xf);
            QString xt = QStringLiteral("场外 (%1,%2)")
                             .arg(overlay_.ourExcluded[i].x, 0, 'f', 0)
                             .arg(overlay_.ourExcluded[i].y, 0, 'f', 0);
            QRectF xr(w.x() - 45, w.y() + 13, 90, 15);
            p.setPen(QColor(0, 0, 0, 200));
            for (int ddx = -1; ddx <= 1; ++ddx)
                for (int ddy = -1; ddy <= 1; ++ddy)
                    if (ddx || ddy)
                        p.drawText(xr.translated(ddx, ddy), Qt::AlignCenter, xt);
            p.setPen(QColor(200, 200, 200));
            p.drawText(xr, Qt::AlignCenter, xt);
            xf.setPointSize(xOld); p.setFont(xf);
        }

        // 已解码对手: 编号+朝向三角叠加(独立支线, 与上面的圆点按像素位置自然重合)。
        // 三角样式与我方一致(2026-07-20 用户要求), 仅配色用对方色区分。
        for (int i = 0; i < overlay_.numOppIdent; ++i) {
            const Vec2& px = overlay_.oppIdentPixel[i];
            if (px.x < 0) continue;
            QPointF w = sourceToWidget(QPointF(px.x, px.y));
            const double th = overlay_.oppIdentWorld[i].theta;   // 解码朝向(图像系)
            const double dx = std::cos(th), dy = std::sin(th);
            const double px_ = -dy, py_ = dx;
            const double rC = 12.0, gap = 2.0, len = 11.0, halfW = 7.0;
            QPointF tip(w.x() + (rC + gap + len) * dx, w.y() + (rC + gap + len) * dy);
            QPointF b1(w.x() + (rC + gap) * dx + halfW * px_,
                       w.y() + (rC + gap) * dy + halfW * py_);
            QPointF b2(w.x() + (rC + gap) * dx - halfW * px_,
                       w.y() + (rC + gap) * dy - halfW * py_);
            QPolygonF tri; tri << tip << b1 << b2;
            p.setPen(QPen(Qt::black, 1));
            QColor oc2 = oppColor_.lighter(150); oc2.setAlpha(230);
            p.setBrush(oc2);
            p.drawPolygon(tri);
            // 编号: 深酒红粗体(2026-07-20: 白字在对方色圆点上不显眼, 用户要求深色非黑)
            QFont nf = p.font(); int nOld = nf.pointSize();
            nf.setPointSize(11); nf.setBold(true); p.setFont(nf);
            p.setPen(QColor(120, 0, 40));
            p.drawText(QRectF(w.x() - 10, w.y() - 10, 20, 20), Qt::AlignCenter,
                       QString::number(overlay_.oppIdentIDs[i] + 1));
            nf.setPointSize(nOld); p.setFont(nf);
        }

        // 球：橙色实心圈，画在图像里球的实际像素位置
        if (overlay_.ballVisible && overlay_.ballPixel.x >= 0) {
            QPointF b = sourceToWidget(QPointF(overlay_.ballPixel.x,
                                               overlay_.ballPixel.y));
            p.setPen(QPen(Qt::white, 2));
            p.setBrush(QColor(0, 200, 255, 230));   // 亮青色
            p.drawEllipse(b, 9, 9);
            p.setPen(QColor(0, 200, 255));
            p.drawText(QRectF(b.x() - 30, b.y() - 26, 60, 16),
                       Qt::AlignCenter, QStringLiteral("Ball"));
            // 球世界坐标（cm）——与车坐标同系(vision 输出)，描边+亮青，任何背景清晰
            QFont bf = p.font(); int bOld = bf.pointSize();
            bf.setPointSize(9); bf.setBold(true); p.setFont(bf);
            QString ballCoord = worldCoordText(overlay_.ball.x, overlay_.ball.y);
            QRectF bcRect(b.x() - 40, b.y() + 11, 80, 15);
            p.setPen(QColor(0, 0, 0, 200));
            for (int ddx = -1; ddx <= 1; ++ddx)
                for (int ddy = -1; ddy <= 1; ++ddy)
                    if (ddx || ddy)
                        p.drawText(bcRect.translated(ddx, ddy),
                                   Qt::AlignCenter, ballCoord);
            p.setPen(QColor(0, 220, 255));
            p.drawText(bcRect, Qt::AlignCenter, ballCoord);
            bf.setPointSize(bOld); p.setFont(bf);
        }
        p.setRenderHint(QPainter::Antialiasing, false);
    }

    drawExpectedRoute(p);
    // 层 3：拖选橡皮筋
    if (selectionEnabled_ && (selecting_ || rubberBand_.isValid())) {
        p.setRenderHint(QPainter::Antialiasing, false);
        p.setPen(QPen(Qt::red, 1));
        p.setBrush(Qt::NoBrush);
        p.drawRect(rubberBand_.normalized());
    }

    // 层 3.5: 放大镜框(粗实亮线, 用户定稿): 跟随=亮黄, 锁定=亮绿——一眼分清状态。
    // 防呆(2026-07-16 用户要求): 状态文字直接画在框旁(注意力在哪提示在哪),
    // 底衬半透明黑条保证任何画面上可读。
    if (selectionEnabled_ && !loupeRect_.isNull() && hasFrame_) {
        p.setRenderHint(QPainter::Antialiasing, false);
        QColor c = loupeLocked_ ? QColor(0, 255, 96) : QColor(255, 216, 0);
        QRectF box(sourceToWidget(loupeRect_.topLeft()),
                   sourceToWidget(loupeRect_.bottomRight()));
        p.setPen(QPen(c, 3, Qt::SolidLine));
        p.setBrush(Qt::NoBrush);
        p.drawRect(box);
        const QString tip = loupeLocked_
            ? QStringLiteral("已锁定 · 右键解锁")
            : QStringLiteral("跟随中 · 左键锁定");
        QFont f = p.font(); f.setPointSize(10); f.setBold(true); p.setFont(f);
        QRectF tr = p.fontMetrics().boundingRect(tip).adjusted(-4, -2, 4, 2);
        // 文字放框上方; 顶到画面边缘时落到框下方
        tr.moveTopLeft(QPointF(box.left(), box.top() - tr.height() - 3));
        if (tr.top() < 2) tr.moveTopLeft(QPointF(box.left(), box.bottom() + 3));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0, 0, 0, 160));
        p.drawRect(tr);
        p.setPen(c);
        p.drawText(tr, Qt::AlignCenter, tip);
    }

    // 层 4：标定叠加
    if (calibVisible_ && hasFrame_) {
        p.setRenderHint(QPainter::Antialiasing, false);
        if (calibCrosshair_.x() >= 0) {
            QPointF c = sourceToWidget(calibCrosshair_);
            p.setPen(QPen(QColor(0, 255, 255), 1));
            p.drawLine(QPointF(0, c.y()), QPointF(width(), c.y()));
            p.drawLine(QPointF(c.x(), 0), QPointF(c.x(), height()));
        }
        p.setRenderHint(QPainter::Antialiasing, true);
        for (int i = 0; i < calibPoints_.size(); ++i) {
            QPointF w = sourceToWidget(calibPoints_[i]);
            p.setPen(QPen(Qt::black, 1));
            p.setBrush(QColor(255, 220, 0));
            p.drawEllipse(w, 5, 5);
            p.setPen(Qt::white);
            p.drawText(QRectF(w.x() - 12, w.y() - 24, 24, 14),
                       Qt::AlignCenter, QString::number(i + 1));
        }
    }
}

// ── 诊断叠加·世界(vision系)cm→源像素仿射拟合(task#18) ──────────
// 用本帧 vision 已提供的(vision世界cm, 源像素)检测点对最小二乘拟合 world→pixel 仿射。
// 相机近俯视, 残差可忽略。纯读 overlay_, 不改任何状态。点<3/共线 → worldMapValid_=false。
void FieldViewWidget::rebuildWorldMap() {
    worldMapValid_ = false;
    if (!hasOverlay_) return;
    double Sxx=0,Sxy=0,Sx=0,Syy=0,Sy=0,Sn=0, Sxu=0,Syu=0,Su=0,Sxv=0,Syv=0,Sv=0; int n=0;
    auto add = [&](Vec2 wpt, Vec2 px){
        if (px.x < 0) return;
        double X=wpt.x,Y=wpt.y,u=px.x,v=px.y;
        Sxx+=X*X;Sxy+=X*Y;Sx+=X;Syy+=Y*Y;Sy+=Y;Sn+=1; Sxu+=X*u;Syu+=Y*u;Su+=u;Sxv+=X*v;Syv+=Y*v;Sv+=v; ++n;
    };
    for (int i=0;i<overlay_.numOurRobots;++i) add({overlay_.ourRobots[i].x,overlay_.ourRobots[i].y}, overlay_.ourRobotsPixel[i]);
    for (int i=0;i<overlay_.numOpponentsRaw;++i) add(overlay_.opponentsRawWorld[i], overlay_.opponentsPixel[i]);
    if (overlay_.ballVisible) add(overlay_.ball, overlay_.ballPixel);
    if (n < 3) return;
    double M[3][3]={{Sxx,Sxy,Sx},{Sxy,Syy,Sy},{Sx,Sy,Sn}};
    double det = M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1]) - M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0]) + M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]);
    if (std::abs(det) < 1e-6) return;   // 退化(共线)
    double inv[3][3];
    inv[0][0]=(M[1][1]*M[2][2]-M[1][2]*M[2][1])/det; inv[0][1]=(M[0][2]*M[2][1]-M[0][1]*M[2][2])/det; inv[0][2]=(M[0][1]*M[1][2]-M[0][2]*M[1][1])/det;
    inv[1][0]=(M[1][2]*M[2][0]-M[1][0]*M[2][2])/det; inv[1][1]=(M[0][0]*M[2][2]-M[0][2]*M[2][0])/det; inv[1][2]=(M[0][2]*M[1][0]-M[0][0]*M[1][2])/det;
    inv[2][0]=(M[1][0]*M[2][1]-M[1][1]*M[2][0])/det; inv[2][1]=(M[0][1]*M[2][0]-M[0][0]*M[2][1])/det; inv[2][2]=(M[0][0]*M[1][1]-M[0][1]*M[1][0])/det;
    double bu[3]={Sxu,Syu,Su}, bv[3]={Sxv,Syv,Sv};
    for (int r=0;r<3;++r){ wm_[r]=inv[r][0]*bu[0]+inv[r][1]*bu[1]+inv[r][2]*bu[2]; wm_[3+r]=inv[r][0]*bv[0]+inv[r][1]*bv[1]+inv[r][2]*bv[2]; }
    worldMapValid_ = true;
}
QPointF FieldViewWidget::worldCmToWidget(Vec2 cm) const {
    double u = wm_[0]*cm.x + wm_[1]*cm.y + wm_[2];
    double v = wm_[3]*cm.x + wm_[4]*cm.y + wm_[5];
    return sourceToWidget(QPointF(u, v));
}

// ── 标定接口 ──────────────────────────────────────────────

void FieldViewWidget::setCalibVisible(bool v) { calibVisible_ = v; update(); }
void FieldViewWidget::setCalibOverlay(QPointF ch, const QVector<QPointF>& pts) {
    calibCrosshair_ = ch; calibPoints_ = pts; update();
}

// ── 坐标映射 ──────────────────────────────────────────────

QRect FieldViewWidget::currentDisplayRect() const {
    return calcDisplayRect(displayImage_.size(), size());
}

QPointF FieldViewWidget::sourceToWidget(QPointF src) const {
    QRect dr = currentDisplayRect();
    if (dr.isEmpty() || sourceSize_.isEmpty()) return src;
    double sx = static_cast<double>(dr.width())  / sourceSize_.width();
    double sy = static_cast<double>(dr.height()) / sourceSize_.height();
    return {dr.x() + src.x() * sx, dr.y() + src.y() * sy};
}

QPoint FieldViewWidget::widgetToSource(QPoint w) const {
    QRect dr = currentDisplayRect();
    if (dr.isEmpty() || sourceSize_.isEmpty()) return w;
    double sx = static_cast<double>(sourceSize_.width())  / dr.width();
    double sy = static_cast<double>(sourceSize_.height()) / dr.height();
    int x = static_cast<int>((w.x() - dr.x()) * sx);
    int y = static_cast<int>((w.y() - dr.y()) * sy);
    return {std::clamp(x, 0, sourceSize_.width()  - 1),
            std::clamp(y, 0, sourceSize_.height() - 1)};
}

// ── 场地网格 ──────────────────────────────────────────────

// 矢量待机球场(2026-07-20 三版): bmp 缩放清晰度/铺满/完整三者难两全(一版
// cover-crop 裁边、二版补边有色差、上采样发糊), 改为按控件实际尺寸现画——
// 条纹草皮铺满全区, 场线(FIRA MiroSot 220×180 全要素)等比居中, 任意窗口清晰。
void FieldViewWidget::drawIdleField(QPainter& p) {
    const int W = width(), H = height();
    // 草皮: 两色竖条纹(真实球场修剪纹理)
    const QColor g1(40, 116, 46), g2(48, 132, 54);
    const int nStripes = std::max(8, W / 90);
    const double sw = static_cast<double>(W) / nStripes;
    for (int i = 0; i < nStripes; ++i)
        p.fillRect(QRectF(i * sw, 0, sw + 1.0, H), (i & 1) ? g1 : g2);

    // 场线: 世界 220×180 + 四周 12cm 裙边, 等比居中(裙边保证球门画得下)
    const double s = std::min(W / 244.0, H / 204.0);
    const double ox = (W - 220.0 * s) / 2.0, oy = (H - 180.0 * s) / 2.0;
    auto X = [&](double wx) { return ox + wx * s; };
    auto Y = [&](double wy) { return oy + wy * s; };
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(QColor(255, 255, 255, 235), std::max(2.0, 1.2 * s),
                  Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(Qt::NoBrush);

    // 边界(四角 7cm 45°倒角, 与真实场地/标定模型一致)
    QPainterPath border;
    border.moveTo(X(7), Y(0));
    border.lineTo(X(213), Y(0));   border.lineTo(X(220), Y(7));
    border.lineTo(X(220), Y(173)); border.lineTo(X(213), Y(180));
    border.lineTo(X(7), Y(180));   border.lineTo(X(0), Y(173));
    border.lineTo(X(0), Y(7));     border.closeSubpath();
    p.drawPath(border);

    // 中线 + 中圈(r=25)
    p.drawLine(QPointF(X(110), Y(0)), QPointF(X(110), Y(180)));
    p.drawEllipse(QPointF(X(110), Y(90)), 25 * s, 25 * s);

    // 大禁区(深35, y∈[50,130]) / 小禁区(深15, y∈[65,115])
    p.drawRect(QRectF(X(0), Y(50), 35 * s, 80 * s));
    p.drawRect(QRectF(X(185), Y(50), 35 * s, 80 * s));
    p.drawRect(QRectF(X(0), Y(65), 15 * s, 50 * s));
    p.drawRect(QRectF(X(205), Y(65), 15 * s, 50 * s));

    // 球门(门线外侧, 宽40 深8 示意)
    p.drawRect(QRectF(X(0) - 8 * s, Y(70), 8 * s, 40 * s));
    p.drawRect(QRectF(X(220), Y(70), 8 * s, 40 * s));

    // 自由球点十字(四分点)
    auto cross = [&](double wx, double wy) {
        const double c = 3.0 * s;
        p.drawLine(QPointF(X(wx) - c, Y(wy)), QPointF(X(wx) + c, Y(wy)));
        p.drawLine(QPointF(X(wx), Y(wy) - c), QPointF(X(wx), Y(wy) + c));
    };
    cross(55, 45); cross(165, 45); cross(55, 135); cross(165, 135);
}

void FieldViewWidget::drawFieldGrid(QPainter& p) {
    p.setPen(QPen(QColor(255,255,255,60), 1, Qt::DashLine));
    double w = width(), h = height();
    p.drawLine(QPointF(w/2,0), QPointF(w/2,h));
    p.drawEllipse(QPointF(w/2,h/2), 30, 30);
    double sx = w/220.0, sy = h/180.0;
    p.setPen(QPen(QColor(255,255,255,100),1));
    p.drawRect(QRectF(0, h*0.25, 35*sx, h*0.5));
    p.drawRect(QRectF(w-35*sx, h*0.25, 35*sx, h*0.5));
}

// ── 机器人 ────────────────────────────────────────────────

void FieldViewWidget::drawRobot(QPainter& p, Vec2 world, double th, int id, const QColor& c) {
    QPointF pt = worldToWidget(world);
    double r = 8.0;
    p.setPen(QPen(c.darker(150), 2));
    p.setBrush(c);
    p.drawEllipse(pt, r, r);
    p.setPen(QPen(Qt::white, 2));
    p.drawLine(pt, {pt.x()+r*1.5*std::cos(th), pt.y()-r*1.5*std::sin(th)});
    if (id >= 0) {
        p.setPen(Qt::white);
        QFont f = p.font(); f.setPointSize(8); p.setFont(f);
        p.drawText(QRectF(pt.x()-10,pt.y()-25,20,15), Qt::AlignCenter, QString::number(id+1));
    }
}

// ── 球 ────────────────────────────────────────────────────

void FieldViewWidget::drawBall(QPainter& p, Vec2 world, bool vis) {
    QPointF pt = worldToWidget(world);
    p.setPen(QPen(vis ? Qt::red : Qt::darkRed, 2));
    p.setBrush(vis ? QColor(255,128,0) : QColor(100,60,0));
    p.drawEllipse(pt, 5, 5);
}

QPointF FieldViewWidget::worldToWidget(Vec2 world) const {
    double sx = width() /220.0, sy = height()/180.0, s = std::min(sx, sy);
    double ox = (width()-220.0*s)/2, oy = (height()-180.0*s)/2;
    return {ox+world.x*s, oy+(180.0-world.y)*s};
}

// ── 拖选 ──────────────────────────────────────────────────

void FieldViewWidget::setSelectionEnabled(bool en) {
    selectionEnabled_ = en;
    if (!en) { selecting_ = false; rubberBand_ = {}; loupeLocked_ = false; loupeRect_ = {}; }
    // 放大镜跟随需要无按键的 mouseMove 事件(仅采色模式开启, 平时不产生事件噪声)
    setMouseTracking(en);
    setCursor(en ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

// 放大镜采色 v2(2026-07-16 用户定稿): 固定 64px 小框跟随光标, 选区实时经既有
// regionSelected 管线送右侧放大区; 左键单击=锁定(框定住, 去右侧安心点顶点采色),
// 右键=解锁继续跟随, 取下一辆车/球的颜色。仅采色选区模式生效, 不打扰标定页。
static QRect loupeAt(QPoint srcCenter, const QSize& src, int side) {
    int x = std::clamp(srcCenter.x() - side / 2, 0, std::max(0, src.width()  - side));
    int y = std::clamp(srcCenter.y() - side / 2, 0, std::max(0, src.height() - side));
    return {x, y, side, side};
}

void FieldViewWidget::mousePressEvent(QMouseEvent* e) {
    // 右键: 解锁放大镜(仅锁定态消费右键; 其余情况右键留给未来菜单)
    if (selectionEnabled_ && e->button() == Qt::RightButton && loupeLocked_) {
        loupeLocked_ = false;
        loupeRect_ = loupeAt(widgetToSource(e->pos()), sourceSize_, kLoupeSrc);
        emit regionSelected(loupeRect_);
        update();
        return;
    }
    if (selectionEnabled_ && e->button() == Qt::LeftButton && hasFrame_) {
        selecting_ = true; rubberBand_ = QRect(e->pos(), QSize(1,1)); update(); return;
    }
    emit pixelClicked(widgetToSource(e->pos()));
}

void FieldViewWidget::mouseMoveEvent(QMouseEvent* e) {
    if (selecting_ && (e->buttons() & Qt::LeftButton)) {
        rubberBand_.setBottomRight(e->pos()); update();
        return;
    }
    // 放大镜跟随(未锁定+采色模式): 框心=光标, 实时送右侧(setMouseTracking 已开)
    if (selectionEnabled_ && !loupeLocked_ && hasFrame_ && !sourceSize_.isEmpty()) {
        QRect r = loupeAt(widgetToSource(e->pos()), sourceSize_, kLoupeSrc);
        if (r != loupeRect_) {
            loupeRect_ = r;
            emit regionSelected(loupeRect_);
            update();
        }
    }
}

void FieldViewWidget::mouseReleaseEvent(QMouseEvent* e) {
    if (!selecting_ || e->button() != Qt::LeftButton) return;
    selecting_ = false;
    QRect sel = rubberBand_.normalized().intersected(rect());
    // 几乎没拖动 = 单击 → 锁定放大镜(用户定稿: 点一下固定, 去右侧采色;
    // 原"单击即整帧自动阈值"让位于此, 精准采样统一走右侧放大区)
    if (sel.width() < 3 || sel.height() < 3) {
        rubberBand_ = {}; update();
        loupeRect_ = loupeAt(widgetToSource(e->pos()), sourceSize_, kLoupeSrc);
        loupeLocked_ = true;
        emit regionSelected(loupeRect_);
        return;
    }
    rubberBand_ = sel; update();
    emit regionSelected(QRect(widgetToSource(sel.topLeft()),
                              widgetToSource(sel.bottomRight())).normalized());
}

} // namespace fira::ui
