#pragma once
/// @file Std13Widget.hpp
/// @brief "13取7"属性页 — 标准动作(7 点绕障+射门)的参数与选点
///
/// 替代 13取7 旧 MFC 主界面右侧那一栏(车号/方法/半径/速度/A-M 勾选/顺逆时针)。
/// 勾选"启用"后, 比赛页"开始比赛"改走 13取7 标准动作而不是 5v5 策略。

#include <QWidget>
#include <array>
#include "std13/Std13Runner.hpp"

class QCheckBox;
class QSpinBox;
class QDoubleSpinBox;
class QComboBox;
class QLabel;
class QSlider;

namespace fira::ui {

class Std13Widget : public QWidget {
    Q_OBJECT

public:
    explicit Std13Widget(QWidget* parent = nullptr);

    bool enabled() const;
    int  selectedCount() const;
    /// 界面参数(不含 rightHalf, 由比赛页半场决定)
    fira::std13::Params params() const;
    void showStatus(const fira::std13::Status& st, bool running);
    void applyTrialParameters(double radius,int line,int circle,int shoot);
    void setTrialBounds(double rMin,double rMax,int lMin,int lMax,int cMin,int cMax,int sMin,int sMax);
signals:
    void shotTuningChanged();

private:
    void updateCount();
    void load();
    void save() const;

    QCheckBox*      chkEnable_ = nullptr;
    QSpinBox*       spinRobot_ = nullptr;
    QComboBox*      comboRadius_ = nullptr;
    QDoubleSpinBox* spinR2_ = nullptr;
    QSpinBox*       spinLine_ = nullptr;
    QSpinBox*       spinCircle_ = nullptr;
    QSpinBox*       spinShoot_ = nullptr;
    std::array<QCheckBox*, 13> chkPt_{};
    std::array<QComboBox*, 8>  comboClock_{};   // [1..7]
    QLabel* lblCount_  = nullptr;
    QLabel* lblStatus_ = nullptr;
};

} // namespace fira::ui
