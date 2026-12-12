#pragma once
/// @file GameControlWidget.hpp
/// @brief 比赛控制属性页 — 比赛启停与手动遥控
/// @date 2026-07-08
///
/// 替代原版 MFC CPropGame + CPropDecision

#include <QWidget>
#include <QPushButton>
#include <QRadioButton>
#include <QComboBox>
#include <QCheckBox>
#include <QLabel>
#include <QTimer>
#include <QSpinBox>
#include "core/Types.hpp"

namespace fira::ui {

class GameControlWidget : public QWidget {
    Q_OBJECT

public:
    explicit GameControlWidget(QWidget* parent = nullptr);

    FieldHalf  fieldHalf()  const;
    StartMode  startMode()  const;
    StartState startState() const;
    int        dqDirect()   const;   ///< 点球攻·开局动作(0=右拐/1=直冲/2=左拐)
    int        dqsmDirect() const;   ///< 点球守·门将预判(0=下侧74/1=居中/2=上侧106)

    /// 当前手动遥控按住的车号(0-4), 无则 -1。MainWindow 视觉环路查询: 手动按住
    /// 期间压住归位/比赛的自动发送——否则自动环路(套 wheel_trim)与手动(原始)两个
    /// 发送源打架, 车3被 trimL3 套上走弧(2026-07-25: usb340工具直、我方软件弯=归位
    /// 环路并发抢发实锤)。按住=独占, 松开归位恢复。
    int manualActiveRobot() const { return activeRobot_; }
    int manualLeft()  const { return activeLeft_; }   // 当前手动左轮指令(连续帧发送用)
    int manualRight() const { return activeRight_; }  // 当前手动右轮指令

signals:
    void startGame();
    void stopGame();
    void resetGame();
    void manualCommand(int robotNo, int left, int right);

private slots:
    void onManualFront(int robotNo);
    void onManualBack(int robotNo);
    void onManualLeft(int robotNo);
    void onManualRight(int robotNo);
    void onManualStop(int robotNo);

private:
    // Left/Right half
    QRadioButton* radioLeftHalf_  = nullptr;
    QRadioButton* radioRightHalf_ = nullptr;

    // Start mode
    QComboBox* comboStartMode_ = nullptr;
    QComboBox* comboDqDirect_   = nullptr;  // 点球攻·开局动作
    QComboBox* comboDqsmDirect_ = nullptr;  // 点球守·门将预判

    // Start state
    QRadioButton* radioAttack_  = nullptr;
    QRadioButton* radioDefense_ = nullptr;

    // 策略选择板块(唯一开关; 其余增强已内置常开, 进化参数开关已移除)

    // Game buttons
    QPushButton* btnStart_ = nullptr;
    QPushButton* btnStop_  = nullptr;
    QPushButton* btnReset_ = nullptr;

    // Manual control per robot
    struct RobotControls {
        QPushButton* front = nullptr;
        QPushButton* back  = nullptr;
        QPushButton* left  = nullptr;
        QPushButton* right = nullptr;
        QPushButton* stop  = nullptr;
    };
    RobotControls robotCtrls_[5];
    QSpinBox* manualSpeedSpin_ = nullptr;   ///< 手动遥控轮速(静摩擦标定爬坡用, 默认40)
    int manualSpeed() const;                ///< 当前手动轮速(spin未建时回退40)

    // 车载接收板有指令超时保护，单发一次指令很快就被判定"失联"而不驱动电机，
    // 按住方向键期间必须持续重发才能让车真的跑起来（现场实测验证过）。
    QTimer* manualRepeatTimer_ = nullptr;
    int activeRobot_ = -1;
    int activeLeft_  = 0;
    int activeRight_ = 0;
    void startManualHold(int robotNo, int left, int right);
    void stopManualHold(int robotNo);
};

} // namespace fira::ui
