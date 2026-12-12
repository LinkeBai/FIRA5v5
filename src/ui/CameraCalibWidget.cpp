/// @file CameraCalibWidget.cpp
/// @brief 相机标定属性页 — 16 点手动标定（方向键微调十字准线）
/// @date 2026-07-08
///
/// 替代原版 MFC CPropBoundset。标定流程：
///   1. 方向键移动十字准线对准标定点
///   2. 点击 Record Point 记录图像坐标
///   3. 至少 8 点后点击 Calibrate 计算 CameraParams

#include "CameraCalibWidget.hpp"
#include "vision/Calibration.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>

namespace fira::ui {

const char* CameraCalibWidget::pointName(int i) {
    static const char* kNames[kNumCalibPoints] = {
        "左上角",           "上边线中点",       "右上角",
        "右门线×禁区上边",   "右门线×禁区下边",   "右下角",
        "下边线中点",        "左下角",           "左门线×禁区下边",
        "左门线×禁区上边",   "左禁区上外角",      "中圈上交点",
        "右禁区上外角",      "右禁区下外角",      "中圈下交点",
        "左禁区下外角",
    };
    return (i >= 0 && i < kNumCalibPoints) ? kNames[i] : "";
}

// ═══════════════════════════════════════════════════════════════
//  构造与 UI 布局
// ═══════════════════════════════════════════════════════════════

CameraCalibWidget::CameraCalibWidget(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(10, 10, 10, 10);
    layout->setSpacing(10);

    // ── 一键自动标定(2026-07-20 改版: 首选流程置顶, 手动降为备用) ──
    // 空场点一下→抓帧→拟合畸变+单应→部署→热加载, 约 5 秒; 流程在 MainWindow。
    auto* autoGroup = new QGroupBox(QStringLiteral("自动标定(首选)"));
    auto* autoLay = new QVBoxLayout(autoGroup);
    btnAutoCalib_ = new QPushButton(QStringLiteral("一键自动标定"));
    btnAutoCalib_->setMinimumHeight(56);
    QFont af = btnAutoCalib_->font();
    af.setPointSize(13);
    btnAutoCalib_->setFont(af);
    btnAutoCalib_->setStyleSheet("font-weight: bold;");
    btnAutoCalib_->setToolTip(QStringLiteral(
        "全自动: 场上有车/球也可直接点击, 自动抓帧→拟合畸变+单应→部署→立即生效, 约5秒。\n"
        "精度约 0.7cm(手动16点约 2-8cm)。需要本机 python+numpy+scipy+opencv-python。"));
    connect(btnAutoCalib_, &QPushButton::clicked,
            this, &CameraCalibWidget::autoCalibRequested);
    autoLay->addWidget(btnAutoCalib_);
    // 视差校准(2026-07-23): 相机拍到的是7.5cm车顶, 需要一个"相机高度"参数
    // 把车顶投影收回车底。放一台车在已知点, 一键反解, 免卷尺。
    auto* btnParallax = new QPushButton(QStringLiteral("视差校准(一台车放左大禁区上角)"));
    btnParallax->setToolTip(QStringLiteral(
        "场上只留一台车, 车中心正压在【左大禁区上外角】线交点(世界35,50)上,\n"
        "点此按钮: 自动反解相机高度并立即生效(写入 parallax.ini)。\n"
        "作用: 消除车顶视差(后卫线前提/射门瞄偏/边缘读数偏小的系统性根因)。"));
    connect(btnParallax, &QPushButton::clicked,
            this, &CameraCalibWidget::parallaxCalibRequested);
    autoLay->addWidget(btnParallax);
    autoStatusLabel_ = new QLabel(QStringLiteral("点击上方按钮即可(场上有车/球不用挪), 全程自动, 无需重启"));
    autoStatusLabel_->setWordWrap(true);
    autoStatusLabel_->setAlignment(Qt::AlignHCenter);
    autoLay->addWidget(autoStatusLabel_);
    layout->addWidget(autoGroup);

    // ── 手动 16 点标定(备用): 布局照老版"标定"页(IDD_PROPPAGE_BOUNDSET) ──
    //   左"微调"组框(上/左/右/下 十字), 右竖排 记录点/撤销点/开始标定
    // 控件保持固定尺寸/原有长宽比(2026-07-08: 弹性撑满会拉变形, 已改回)
    auto* manualGroup = new QGroupBox(QStringLiteral("手动16点标定(备用, 自动失败时用)"));
    auto* manualLay = new QVBoxLayout(manualGroup);

    // 状态行 — 多行提示，占满页宽 + 自动换行防止文字被裁切。
    // 注意：addWidget 不能带 Qt::AlignHCenter（会让 label 收缩到内容宽度，
    // wordWrap 失效导致长文本溢出）——文字居中改用 setAlignment。
    statusLabel_ = new QLabel(QStringLiteral("第 1 点：左上角 (0,0)\n点击画面定位，方向键微调"));
    statusLabel_->setWordWrap(true);
    statusLabel_->setAlignment(Qt::AlignHCenter | Qt::AlignVCenter);
    statusLabel_->setMinimumHeight(48);   // 至少两行中文的高度
    statusLabel_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Minimum);
    QFont f = statusLabel_->font();
    f.setPointSize(11);
    statusLabel_->setFont(f);
    manualLay->addWidget(statusLabel_);

    manualLay->addStretch(1);   // 上方留白 → 中段垂直居中

    auto* midRow = new QHBoxLayout;
    midRow->addStretch(1);   // 左侧留白 → 水平居中

    // ── 微调（原 GROUPBOX "微调"：上/左/右/下 正方形按钮十字排列）──
    auto* dpadGroup = new QGroupBox(QStringLiteral("微调"));
    auto* dpad = new QGridLayout;
    dpad->setSpacing(6);
    btnUp_    = new QPushButton(QStringLiteral("上"));
    btnDown_  = new QPushButton(QStringLiteral("下"));
    btnLeft_  = new QPushButton(QStringLiteral("左"));
    btnRight_ = new QPushButton(QStringLiteral("右"));
    for (auto* b : {btnUp_, btnDown_, btnLeft_, btnRight_}) {
        b->setFixedSize(64, 64);   // 固定正方形（老版 25×25 方钮的放大版）
        QFont bf = b->font();
        bf.setPointSize(12);
        b->setFont(bf);
    }
    dpad->addWidget(btnUp_,    0, 1);
    dpad->addWidget(btnLeft_,  1, 0);
    dpad->addWidget(btnRight_, 1, 2);
    dpad->addWidget(btnDown_,  2, 1);
    dpadGroup->setLayout(dpad);
    dpadGroup->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    midRow->addWidget(dpadGroup);

    midRow->addSpacing(18);

    // ── 右侧竖排（原 记录点/撤销点/开始标定 53×24，均匀分布）──
    auto* rightCol = new QVBoxLayout;
    rightCol->setSpacing(20);
    btnRecord_ = new QPushButton(QStringLiteral("记录点"));
    btnRepeal_ = new QPushButton(QStringLiteral("撤销点"));
    btnCalib_  = new QPushButton(QStringLiteral("开始标定"));
    for (auto* b : {btnRecord_, btnRepeal_, btnCalib_}) {
        b->setFixedSize(110, 48);   // 固定尺寸（老版 53×24 DLU 同比例）
        QFont bf = b->font();
        bf.setPointSize(11);
        b->setFont(bf);
    }
    btnCalib_->setStyleSheet("font-weight: bold;");
    rightCol->addStretch();
    rightCol->addWidget(btnRecord_);
    rightCol->addWidget(btnRepeal_);
    rightCol->addWidget(btnCalib_);
    rightCol->addStretch();
    midRow->addLayout(rightCol);

    midRow->addStretch(1);   // 右侧留白
    manualLay->addLayout(midRow);

    manualLay->addStretch(1);   // 下方留白 → 中段垂直居中

    // 步长（新版补充：老版微调固定 1 像素/次）
    auto* stepLayout = new QHBoxLayout;
    stepLayout->addStretch();
    stepLayout->addWidget(new QLabel(QStringLiteral("步长")));
    auto* stepSpin = new QSpinBox;
    stepSpin->setRange(1, 100);
    stepSpin->setValue(1);
    stepSpin->setMinimumWidth(80);
    stepLayout->addWidget(stepSpin);
    stepLayout->addStretch();
    manualLay->addLayout(stepLayout);

    layout->addWidget(manualGroup, 1);   // 手动组吃掉剩余竖向空间

    // Connections
    connect(btnUp_,    &QPushButton::clicked, this, &CameraCalibWidget::onMoveUp);
    connect(btnDown_,  &QPushButton::clicked, this, &CameraCalibWidget::onMoveDown);
    connect(btnLeft_,  &QPushButton::clicked, this, &CameraCalibWidget::onMoveLeft);
    connect(btnRight_, &QPushButton::clicked, this, &CameraCalibWidget::onMoveRight);
    connect(btnRecord_,&QPushButton::clicked, this, &CameraCalibWidget::onRecordPoint);
    connect(btnRepeal_,&QPushButton::clicked, this, &CameraCalibWidget::onRepealPoint);
    connect(btnCalib_, &QPushButton::clicked, this, &CameraCalibWidget::onCalibrate);

    connect(stepSpin, QOverload<int>::of(&QSpinBox::valueChanged),
            [this](int v) { stepSize_ = v; });
}

// ═══════════════════════════════════════════════════════════════
//  标定数据访问
// ═══════════════════════════════════════════════════════════════

CameraParams CameraCalibWidget::params() const {
    // TODO: Return params from actual calibration result
    return {};
}

// ═══════════════════════════════════════════════════════════════
//  十字准线操作
// ═══════════════════════════════════════════════════════════════

void CameraCalibWidget::onMoveUp()    { crosshair_.y -= stepSize_; updateCrosshairDisplay(); emitOverlay(); }
void CameraCalibWidget::onMoveDown()  { crosshair_.y += stepSize_; updateCrosshairDisplay(); emitOverlay(); }
void CameraCalibWidget::onMoveLeft()  { crosshair_.x -= stepSize_; updateCrosshairDisplay(); emitOverlay(); }
void CameraCalibWidget::onMoveRight() { crosshair_.x += stepSize_; updateCrosshairDisplay(); emitOverlay(); }

void CameraCalibWidget::setCrosshair(QPoint sourcePos) {
    // 点击视频画面粗定位（源图像坐标），方向键微调
    crosshair_ = cv::Point2f(static_cast<float>(sourcePos.x()),
                             static_cast<float>(sourcePos.y()));
    updateCrosshairDisplay();
    emitOverlay();
}

void CameraCalibWidget::onRecordPoint() {
    if (currentPoint_ >= kNumCalibPoints) return;
    imagePoints_.push_back(crosshair_);
    worldPoints_.push_back({worldX_[currentPoint_], worldY_[currentPoint_]});
    currentPoint_++;
    if (currentPoint_ < kNumCalibPoints) {
        statusLabel_->setText(QStringLiteral("已记录 %1/%2  下一点：%3 (%4,%5)")
            .arg(currentPoint_).arg(kNumCalibPoints)
            .arg(QString::fromUtf8(pointName(currentPoint_)))
            .arg(worldX_[currentPoint_]).arg(worldY_[currentPoint_]));
    } else {
        statusLabel_->setText(QStringLiteral("16 点已全部记录，可以点\"开始标定\""));
    }
    emitOverlay();
}

void CameraCalibWidget::onRepealPoint() {
    if (currentPoint_ > 0) {
        currentPoint_--;
        imagePoints_.pop_back();
        worldPoints_.pop_back();
    }
    statusLabel_->setText(
        QStringLiteral("标定点 %1/%2").arg(currentPoint_).arg(kNumCalibPoints));
    emitOverlay();
}

void CameraCalibWidget::onCalibrate() {
    if (imagePoints_.size() < 8) {
        statusLabel_->setText(QStringLiteral("至少需要 8 个点，当前 %1 个")
                                  .arg(imagePoints_.size()));
        return;
    }
    // 调用 OpenCV 标定后端（vision::Calibration，替代老版 Tsai 四步法）。
    // 全程 try/catch：标定数值异常绝不允许炸掉程序（降级为"标定失败"提示）。
    try {
        Calibration calib;
        for (size_t i = 0; i < imagePoints_.size(); ++i) {
            calib.addPoint(imagePoints_[i], worldPoints_[i]);
        }
        if (calib.calibrate(cv::Size(1920, 1200))) {
            calib.save("calibration.yml");
            statusLabel_->setText(QStringLiteral("标定成功！已保存 calibration.yml"));
            emit calibrationUpdated(calib.toCameraParams());
        } else {
            statusLabel_->setText(QStringLiteral("标定失败——检查各点是否对应正确的场地位置"));
        }
    } catch (const std::exception& e) {
        statusLabel_->setText(QStringLiteral("标定异常：%1").arg(QString::fromLocal8Bit(e.what())));
    }
}

void CameraCalibWidget::updateCrosshairDisplay() {
    if (currentPoint_ < kNumCalibPoints) {
        statusLabel_->setText(QStringLiteral("准线 (%1,%2)  对准：%3 (%4,%5)")
            .arg(static_cast<int>(crosshair_.x))
            .arg(static_cast<int>(crosshair_.y))
            .arg(QString::fromUtf8(pointName(currentPoint_)))
            .arg(worldX_[currentPoint_]).arg(worldY_[currentPoint_]));
    } else {
        statusLabel_->setText(QStringLiteral("准线 (%1,%2) — 16 点已记满")
            .arg(static_cast<int>(crosshair_.x))
            .arg(static_cast<int>(crosshair_.y)));
    }
}

void CameraCalibWidget::emitOverlay() {
    QVector<QPointF> pts;
    pts.reserve(static_cast<int>(imagePoints_.size()));
    for (const auto& p : imagePoints_) pts.append(QPointF(p.x, p.y));
    emit overlayChanged(QPointF(crosshair_.x, crosshair_.y), pts);
}

void CameraCalibWidget::setAutoCalibStatus(const QString& text) {
    autoStatusLabel_->setText(text);
}

void CameraCalibWidget::setAutoCalibRunning(bool running) {
    btnAutoCalib_->setEnabled(!running);
    btnAutoCalib_->setText(running ? QStringLiteral("标定中…")
                                   : QStringLiteral("一键自动标定"));
}

void CameraCalibWidget::setUiScale(double f) {
    // 等比放大写死尺寸的控件(2026-07-20 用户实锤: 窗口放大按钮只被拉宽,
    // 失去原比例)。基线值 = 构造时的设计尺寸, 每次从基线乘因子, 幂等。
    const auto setPt = [f](QWidget* w, double pt) {
        QFont ft = w->font();
        ft.setPointSizeF(pt * f);
        w->setFont(ft);
    };
    for (auto* b : {btnUp_, btnDown_, btnLeft_, btnRight_}) {
        b->setFixedSize(qRound(64 * f), qRound(64 * f));
        setPt(b, 12);
    }
    for (auto* b : {btnRecord_, btnRepeal_, btnCalib_}) {
        b->setFixedSize(qRound(110 * f), qRound(48 * f));
        setPt(b, 11);
    }
    btnAutoCalib_->setMinimumHeight(qRound(56 * f));
    setPt(btnAutoCalib_, 13);
    statusLabel_->setMinimumHeight(qRound(48 * f));
    setPt(statusLabel_, 11);
    if (auto* sp = findChild<QSpinBox*>())
        sp->setMinimumWidth(qRound(80 * f));
}

} // namespace fira::ui
