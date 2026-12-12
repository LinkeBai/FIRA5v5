/// @file GameControlWidget.cpp
/// @brief 比赛控制属性页 — 半场选择/开球模式/攻防状态/手动遥控
/// @date 2026-07-08
///
/// 替代原版 MFC CPropGame + CPropDecision。提供：
///   - 半场选择（左/右）
///   - 开球模式（Normal/Penalty/Goal Kick/Free Kick/Free Ball）
///   - 攻防状态（Attack/Defense）
///   - 比赛控制按钮（Start/Stop/Reset）
///   - 5 机器人手动遥控（方向键 + 停止）

#include "GameControlWidget.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QButtonGroup>
#include <QSignalBlocker>

namespace fira::ui {

// ═══════════════════════════════════════════════════════════════
//  构造与 UI 布局
// ═══════════════════════════════════════════════════════════════

GameControlWidget::GameControlWidget(QWidget* parent) : QWidget(parent) {
    // 车载接收板有指令超时保护，见 startManualHold() 注释。
    // 【2026-07-25 车3前进走弧修复】原 100ms 间隔在两次发送之间留空档→车端指令
    // 超时→电机断电滑行→下次重启; 车3前进方向起步摩擦不对称使每次重启累积成弧
    // (后退无此偏、故只前进弯; usb340工具连续发不断电所以直)。改 20ms(50Hz)连续
    // 发, 电机不断电=不重启=不累积起步偏, 与 usb340 工具同频。
    manualRepeatTimer_ = new QTimer(this);
    manualRepeatTimer_->setInterval(20);
    connect(manualRepeatTimer_, &QTimer::timeout, this, [this]() {
        if (activeRobot_ >= 0) emit manualCommand(activeRobot_, activeLeft_, activeRight_);
    });

    // 布局照老版"比赛"页（IDD_PROPPAGE_GAME, 235×306）分组结构：
    //   开球方 → 半场选择 → 开球方式 → 比赛按钮，另加手动控制
    //   （手动控制来自老版"策略"页 IDD_PROPPAGE_DECISION 的调试组）
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->setSpacing(6);

    // ── 开球方（原 GROUPBOX "开球方"：我方开球/对方开球）──
    auto* stateGroupBox = new QGroupBox(QStringLiteral("开球方"));
    auto* stateLayout = new QHBoxLayout;
    radioAttack_  = new QRadioButton(QStringLiteral("我方开球"));
    radioDefense_ = new QRadioButton(QStringLiteral("对方开球"));
    radioAttack_->setChecked(true);
    auto* stateGroup = new QButtonGroup(this);
    stateGroup->addButton(radioAttack_);
    stateGroup->addButton(radioDefense_);
    stateLayout->addWidget(radioAttack_);
    stateLayout->addWidget(radioDefense_);
    stateGroupBox->setLayout(stateLayout);
    layout->addWidget(stateGroupBox);

    // ── 半场选择（原 GROUPBOX "半场选择"：左半场/右半场）──
    auto* halfGroup = new QGroupBox(QStringLiteral("半场选择"));
    auto* halfLayout = new QHBoxLayout;
    radioLeftHalf_  = new QRadioButton(QStringLiteral("左半场"));
    radioRightHalf_ = new QRadioButton(QStringLiteral("右半场"));
    radioLeftHalf_->setChecked(true);
    auto* halfBtnGroup = new QButtonGroup(this);
    halfBtnGroup->addButton(radioLeftHalf_);
    halfBtnGroup->addButton(radioRightHalf_);
    halfLayout->addWidget(radioLeftHalf_);
    halfLayout->addWidget(radioRightHalf_);
    halfGroup->setLayout(halfLayout);
    layout->addWidget(halfGroup);

    // ── 开球方式（原 GROUPBOX "开球方式"：普通/点球/门球/任意球/争球）──
    auto* modeGroup = new QGroupBox(QStringLiteral("开球方式"));
    auto* modeLayout = new QHBoxLayout;
    comboStartMode_ = new QComboBox;
    comboStartMode_->addItem(QStringLiteral("普通"),   0);
    comboStartMode_->addItem(QStringLiteral("点球"),   1);
    comboStartMode_->addItem(QStringLiteral("门球"),   2);
    comboStartMode_->addItem(QStringLiteral("任意球"), 3);
    comboStartMode_->addItem(QStringLiteral("争球"),   4);
    modeLayout->addWidget(comboStartMode_);
    // 点球抽签方向(仅"点球"模式消费, 其他模式忽略):
    // 攻方开局(旧 DEDQDirect): 前 11 帧的弧线假动作方向, 之后自动转直冲;
    // 守方预判(旧 DEDQSMDirect): 门将开球窗口内预站到一侧堵角。
    comboDqDirect_ = new QComboBox;
    comboDqDirect_->addItem(QStringLiteral("点球攻:直冲"), 1);
    comboDqDirect_->addItem(QStringLiteral("点球攻:右拐"), 0);
    comboDqDirect_->addItem(QStringLiteral("点球攻:左拐"), 2);
    comboDqDirect_->setToolTip(QStringLiteral(
        "我方罚点球的开局动作: 直冲=全程直线; 右拐/左拐=前0.5秒先弧线晃门将再转直冲。"));
    comboDqsmDirect_ = new QComboBox;
    comboDqsmDirect_->addItem(QStringLiteral("点球守:居中"), 1);
    comboDqsmDirect_->addItem(QStringLiteral("点球守:堵下侧"), 0);
    comboDqsmDirect_->addItem(QStringLiteral("点球守:堵上侧"), 2);
    comboDqsmDirect_->setToolTip(QStringLiteral(
        "对方罚点球时门将的预判: 居中=常规站位; 堵下/上侧=开球1秒内预站到 y=74/106 封角。"));
    modeLayout->addWidget(comboDqDirect_);
    modeLayout->addWidget(comboDqsmDirect_);
    modeGroup->setLayout(modeLayout);
    layout->addWidget(modeGroup);

    // (开球手失联降级/主攻远球救援等内置常开, 策略参数写死——见 MainWindow::syncGameConfig)

    // ── 比赛按钮（原 初始预备/归位/开始比赛/停止比赛）──
    auto* btnGrid = new QGridLayout;
    btnStart_ = new QPushButton(QStringLiteral("开始比赛"));
    btnStop_  = new QPushButton(QStringLiteral("停止比赛"));
    btnReset_ = new QPushButton(QStringLiteral("归位"));
    btnStart_->setStyleSheet("background-color: green; color: white; font-weight: bold;");
    btnStop_->setStyleSheet("background-color: red; color: white;");
    btnStart_->setMinimumHeight(36);
    btnStop_->setMinimumHeight(36);
    btnGrid->addWidget(btnReset_, 0, 0, 1, 2);
    btnGrid->addWidget(btnStart_, 1, 0);
    btnGrid->addWidget(btnStop_,  1, 1);
    layout->addLayout(btnGrid);

    // ── 手动控制（原"策略"页调试组：逐车 前/后/左/右/停）──
    auto* manualGroup = new QGroupBox(QStringLiteral("手动控制"));
    auto* manualGrid = new QGridLayout;
    // 轮速可调(2026-07-20, 静摩擦标定用): 此前写死40, 无法做"6→10→14→18→22"
    // 阈值爬坡。↑↓=平移(L=R=±v), ←→=原地旋转(差动±v), 按住走松开停,
    // 每发一条自动入日志(HAL 手动遥控行)——标定时改这个数, 按住2秒松手即可。
    manualGrid->addWidget(new QLabel(QStringLiteral("轮速")), 5, 0);
    manualSpeedSpin_ = new QSpinBox;
    manualSpeedSpin_->setRange(1, 120);
    manualSpeedSpin_->setValue(40);
    manualSpeedSpin_->setToolTip(QStringLiteral(
        "方向键使用的轮速。静摩擦标定: 从6开始逐档(6/10/14/18/22)按住↑或←各2秒,\n"
        "观察车从哪一档真的动起来; 指令全部自动入日志, 无需手工记录。"));
    manualGrid->addWidget(manualSpeedSpin_, 5, 1, 1, 2);
    for (int i = 0; i < 5; ++i) {
        manualGrid->addWidget(new QLabel(QStringLiteral("%1号车").arg(i + 1)), i, 0);
        robotCtrls_[i].front = new QPushButton("↑");
        robotCtrls_[i].back  = new QPushButton("↓");
        robotCtrls_[i].left  = new QPushButton("←");
        robotCtrls_[i].right = new QPushButton("→");
        robotCtrls_[i].stop  = new QPushButton("■");
        manualGrid->addWidget(robotCtrls_[i].front, i, 1);
        manualGrid->addWidget(robotCtrls_[i].back,  i, 2);
        manualGrid->addWidget(robotCtrls_[i].left,  i, 3);
        manualGrid->addWidget(robotCtrls_[i].right, i, 4);
        manualGrid->addWidget(robotCtrls_[i].stop,  i, 5);

        int r = i;
        connect(robotCtrls_[i].front, &QPushButton::pressed, [this,r]() { onManualFront(r); });
        connect(robotCtrls_[i].back,  &QPushButton::pressed, [this,r]() { onManualBack(r); });
        connect(robotCtrls_[i].left,  &QPushButton::pressed, [this,r]() { onManualLeft(r); });
        connect(robotCtrls_[i].right, &QPushButton::pressed, [this,r]() { onManualRight(r); });
        connect(robotCtrls_[i].stop,  &QPushButton::clicked, [this,r]() { onManualStop(r); });
        // 松开方向键即停车——按下走、松开停，避免点一下车就一直跑
        connect(robotCtrls_[i].front, &QPushButton::released, [this,r]() { onManualStop(r); });
        connect(robotCtrls_[i].back,  &QPushButton::released, [this,r]() { onManualStop(r); });
        connect(robotCtrls_[i].left,  &QPushButton::released, [this,r]() { onManualStop(r); });
        connect(robotCtrls_[i].right, &QPushButton::released, [this,r]() { onManualStop(r); });
    }
    manualGroup->setLayout(manualGrid);
    layout->addWidget(manualGroup);

    // Connections
    connect(btnStart_, &QPushButton::clicked, this, &GameControlWidget::startGame);
    connect(btnStop_,  &QPushButton::clicked, this, &GameControlWidget::stopGame);
    connect(btnReset_, &QPushButton::clicked, this, &GameControlWidget::resetGame);
}

// ═══════════════════════════════════════════════════════════════
//  状态查询
// ═══════════════════════════════════════════════════════════════

FieldHalf GameControlWidget::fieldHalf() const {
    return radioLeftHalf_->isChecked() ? FieldHalf::Left : FieldHalf::Right;
}

StartMode GameControlWidget::startMode() const {
    return static_cast<StartMode>(comboStartMode_->currentData().toInt());
}

StartState GameControlWidget::startState() const {
    return radioAttack_->isChecked() ? StartState::Attack : StartState::Defense;
}

int GameControlWidget::dqDirect() const {
    return comboDqDirect_ ? comboDqDirect_->currentData().toInt() : 1;
}

int GameControlWidget::dqsmDirect() const {
    return comboDqsmDirect_ ? comboDqsmDirect_->currentData().toInt() : 1;
}

// ═══════════════════════════════════════════════════════════════
//  手动遥控
// ═══════════════════════════════════════════════════════════════

// 手动遥控轮速: 界面可调(2026-07-20 静摩擦标定用, 默认40=旧常量)
int GameControlWidget::manualSpeed() const {
    return manualSpeedSpin_ ? manualSpeedSpin_->value() : 40;
}
void GameControlWidget::onManualFront(int r) { int v = manualSpeed(); startManualHold(r,  v,  v); }
void GameControlWidget::onManualBack(int r)  { int v = manualSpeed(); startManualHold(r, -v, -v); }
void GameControlWidget::onManualLeft(int r)  { int v = manualSpeed(); startManualHold(r, -v,  v); }
void GameControlWidget::onManualRight(int r) { int v = manualSpeed(); startManualHold(r,  v, -v); }
void GameControlWidget::onManualStop(int r)  { stopManualHold(r); }

// 车载接收板有指令超时保护：单发一次指令很快被判定"失联"而不驱动电机
// （现场实测确认），按住方向键期间必须按固定间隔持续重发才能让车真的跑起来。
void GameControlWidget::startManualHold(int robotNo, int left, int right) {
    activeRobot_ = robotNo;
    activeLeft_  = left;
    activeRight_ = right;
    emit manualCommand(robotNo, left, right);
    manualRepeatTimer_->start();
}

void GameControlWidget::stopManualHold(int robotNo) {
    manualRepeatTimer_->stop();
    activeRobot_ = -1;
    emit manualCommand(robotNo, 0, 0);
}

} // namespace fira::ui
