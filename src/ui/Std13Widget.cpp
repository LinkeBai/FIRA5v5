#include <limits>
#include "ui/Std13Widget.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QPainter>
#include <QSignalBlocker>
#include <QSlider>

namespace fira::ui {

namespace {
QString iniPath() { return QCoreApplication::applicationDirPath() + "/std13.ini"; }
}

Std13Widget::Std13Widget(QWidget* parent) : QWidget(parent) {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);

    chkEnable_ = new QCheckBox(QStringLiteral("启用 13取7 标准动作（开始比赛时代替 5v5 策略）"));
    chkEnable_->setStyleSheet(QStringLiteral("font-weight:bold;"));
    root->addWidget(chkEnable_);

    // ── 参数 ──
    auto* gParam = new QGroupBox(QStringLiteral("参数"));
    auto* form = new QFormLayout(gParam);
    spinRobot_ = new QSpinBox; spinRobot_->setRange(1, 5); spinRobot_->setValue(1);
    form->addRow(QStringLiteral("执行车号"), spinRobot_);
    comboRadius_ = new QComboBox;
    comboRadius_->addItem(QStringLiteral("小半径（用下面的 r2）"));
    comboRadius_->addItem(QStringLiteral("大半径（旧代码写死 12cm）"));
    form->addRow(QStringLiteral("绕障半径模式"), comboRadius_);
    spinR2_ = new QDoubleSpinBox; spinR2_->setRange(10, std::numeric_limits<double>::max()); spinR2_->setDecimals(1);
    spinR2_->setSuffix(QStringLiteral(" cm")); spinR2_->setValue(10);
    spinR2_->setToolTip(QStringLiteral("可调半径范围4～10cm；固定半径模式仍使用12cm。"));
    form->addRow(QStringLiteral("circle_r2"), spinR2_);
    spinLine_ = new QSpinBox;   spinLine_->setRange(10, 120);   spinLine_->setValue(70);
    spinCircle_ = new QSpinBox; spinCircle_->setRange(10, 120); spinCircle_->setValue(50);
    spinShoot_ = new QSpinBox;  spinShoot_->setRange(10, 120);  spinShoot_->setValue(70);
    form->addRow(QStringLiteral("speed_line"), spinLine_);
    form->addRow(QStringLiteral("speed_circle"), spinCircle_);
    form->addRow(QStringLiteral("speed_shoot"), spinShoot_);
    root->addWidget(gParam);

    // ── 选点: 按场地方位摆放(上=y大, 右=对方球门) ──
    auto* gPts = new QGroupBox(QStringLiteral("障碍点（勾 7 个；我方球门在左）"));
    auto* grid = new QGridLayout(gPts);
    const int rowOfY[] = {150, 120, 90, 60, 30};
    for (int i = 0; i < 13; ++i) {
        const auto x = fira::std13::kPointX[i], y = fira::std13::kPointY[i];
        chkPt_[i] = new QCheckBox(QStringLiteral("%1 (%2,%3)").arg(QChar('A' + i)).arg(x).arg(y));
        int row = 0;
        for (int r = 0; r < 5; ++r) if (rowOfY[r] == (int)y) row = r;
        const int col = x < 80 ? 0 : (x < 140 ? 1 : 2);
        grid->addWidget(chkPt_[i], row, col);
        connect(chkPt_[i], &QCheckBox::toggled, this, [this] { updateCount(); });
        connect(chkPt_[i], &QCheckBox::toggled, this, [this] { emit shotTuningChanged(); });
    }
    lblCount_ = new QLabel;
    grid->addWidget(lblCount_, 5, 0, 1, 2);
    auto* btnClear = new QPushButton(QStringLiteral("全部清除"));
    grid->addWidget(btnClear, 5, 2);
    connect(btnClear, &QPushButton::clicked, this, [this] {
        for (auto* c : chkPt_) c->setChecked(false);
    });
    root->addWidget(gPts);

    // ── 绕向覆盖 ──
    auto* gClock = new QGroupBox(QStringLiteral("绕向（按规划顺序第 k 个障碍；默认自动）"));
    auto* cg = new QGridLayout(gClock);
    for (int k = 1; k <= 7; ++k) {
        comboClock_[k] = new QComboBox;
        comboClock_[k]->addItem(QStringLiteral("自动"), 0);
        comboClock_[k]->addItem(QStringLiteral("逆时针"), 1);
        comboClock_[k]->addItem(QStringLiteral("顺时针"), -1);
        cg->addWidget(new QLabel(QStringLiteral("第%1个").arg(k)), (k - 1) / 4, ((k - 1) % 4) * 2);
        cg->addWidget(comboClock_[k], (k - 1) / 4, ((k - 1) % 4) * 2 + 1);
    }
    root->addWidget(gClock);

    // ── 运行状态 ──
    auto* gSt = new QGroupBox(QStringLiteral("运行状态"));
    auto* sl = new QVBoxLayout(gSt);
    lblStatus_ = new QLabel(QStringLiteral("未运行"));
    lblStatus_->setWordWrap(true);
    sl->addWidget(lblStatus_);
    root->addWidget(gSt);

    auto* tip = new QLabel(QStringLiteral(
        "流程：标定页标定 → 采色页采色 → 本页勾选 7 点并启用 → 比赛页选半场 → 执行车摆到 (37.5, 90) 车头朝对方球门 → 开始比赛。"
        "每次\"开始比赛\"都会从头重来（等同旧程序的\"初始预备\"）。"));
    tip->setWordWrap(true);
    tip->setStyleSheet(QStringLiteral("color:#666;"));
    root->addWidget(tip);
    root->addStretch();

    load();
    updateCount();
    // 任何改动即落盘, 重启软件保留
    auto saveNow = [this] { save(); };
    connect(chkEnable_, &QCheckBox::toggled, this, saveNow);
    connect(spinRobot_, qOverload<int>(&QSpinBox::valueChanged), this, saveNow);
    connect(comboRadius_, qOverload<int>(&QComboBox::currentIndexChanged), this, saveNow);
    connect(spinR2_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, saveNow);
    for (auto* s : {spinLine_, spinCircle_, spinShoot_})
        connect(s, qOverload<int>(&QSpinBox::valueChanged), this, saveNow);
    for (auto* c : chkPt_) connect(c, &QCheckBox::toggled, this, saveNow);
    for (int k = 1; k <= 7; ++k)
        connect(comboClock_[k], qOverload<int>(&QComboBox::currentIndexChanged), this, saveNow);
}

bool Std13Widget::enabled() const { return chkEnable_->isChecked(); }
void Std13Widget::applyTrialParameters(double radius,int line,int circle,int shoot){
    comboRadius_->setCurrentIndex(0);spinR2_->setValue(radius);spinLine_->setValue(line);spinCircle_->setValue(circle);spinShoot_->setValue(shoot);save();emit shotTuningChanged();
}
void Std13Widget::setTrialBounds(double rMin,double rMax,int lMin,int lMax,int cMin,int cMax,int sMin,int sMax){
    spinR2_->setRange(10,std::numeric_limits<double>::max());spinLine_->setRange(lMin,lMax);spinCircle_->setRange(cMin,cMax);spinShoot_->setRange(sMin,sMax);
}

int Std13Widget::selectedCount() const {
    int n = 0;
    for (auto* c : chkPt_) n += c->isChecked();
    return n;
}

void Std13Widget::updateCount() {
    const int n = selectedCount();
    lblCount_->setText(QStringLiteral("已选 %1 / 7").arg(n));
    lblCount_->setStyleSheet(n == 7 ? QStringLiteral("color:green;font-weight:bold;")
                                    : QStringLiteral("color:#c00;font-weight:bold;"));
}

fira::std13::Params Std13Widget::params() const {
    fira::std13::Params p;
    p.isolatedPositionHistory=true;
    p.original1425Shot=true;
    p.rollingShot=false;p.controlFixes=false;p.prepareFinalShot=false;p.smoothTransitions=false;
    p.robotNo     = spinRobot_->value();
    p.smallRadius = comboRadius_->currentIndex() == 0;
    p.r2          = spinR2_->value();
    p.speedLine   = spinLine_->value();
    p.speedCircle = spinCircle_->value();
    p.speedShoot  = spinShoot_->value();
    for (int i = 0; i < 13; ++i) p.selected[i] = chkPt_[i]->isChecked();
    for (int k = 1; k <= 7; ++k) p.clockOverride[k] = comboClock_[k]->currentData().toInt();
    return p;
}

void Std13Widget::showStatus(const fira::std13::Status& st, bool running) {
    if (!running || !st.active) { lblStatus_->setText(QStringLiteral("未运行")); return; }
    QString s;
      if (st.homing) s = st.homeArrived ? QStringLiteral("已归位：旧程序起点（37.5, 90；右半场182.5, 90），车头朝对方球门") : QStringLiteral("执行车归位中：旧程序起点（37.5, 90；右半场182.5, 90）");
      else if (st.goal)          s = QStringLiteral("✅ 已进球，车停下");
    else if (st.shooting) s = QStringLiteral("绕障完成，射门中");
    else                  s = QStringLiteral("绕障中：已绕 %1 / %2").arg(st.circled).arg(st.total);
    if (!st.order.empty()) s += QStringLiteral("\n路线：") + QString::fromStdString(st.order);
    if (!st.robotSeen) s += QStringLiteral("\n⚠ 本帧没识别到执行车，停止输出");
    if (!st.ballSeen)  s += QStringLiteral("\n⚠ 本帧没识别到球");
    lblStatus_->setText(s);
}

void Std13Widget::load() {
    QSettings ini(iniPath(), QSettings::IniFormat);
    chkEnable_->setChecked(ini.value("enable", false).toBool());
    spinRobot_->setValue(ini.value("robotNo", 1).toInt());
    comboRadius_->setCurrentIndex(ini.value("bigRadius", true).toBool() ? 1 : 0);
    spinR2_->setValue(ini.value("r2", 10.0).toDouble());
    spinLine_->setValue(ini.value("speedLine", 70).toInt());
    spinCircle_->setValue(ini.value("speedCircle", 50).toInt());
    spinShoot_->setValue(ini.value("speedShoot", 70).toInt());
    const QString sel = ini.value("points", QString()).toString();
    for (int i = 0; i < 13; ++i) chkPt_[i]->setChecked(sel.contains(QChar('A' + i)));
    for (int k = 1; k <= 7; ++k) {
        const int v = ini.value(QStringLiteral("clock%1").arg(k), 0).toInt();
        comboClock_[k]->setCurrentIndex(v == 1 ? 1 : (v == -1 ? 2 : 0));
    }
}

void Std13Widget::save() const {
    QSettings ini(iniPath(), QSettings::IniFormat);
    ini.setValue("enable", chkEnable_->isChecked());
    ini.setValue("robotNo", spinRobot_->value());
    ini.setValue("bigRadius", comboRadius_->currentIndex() == 1);
    ini.setValue("r2", spinR2_->value());
    ini.setValue("speedLine", spinLine_->value());
    ini.setValue("speedCircle", spinCircle_->value());
    ini.setValue("speedShoot", spinShoot_->value());
    for (const auto* key : {"shotLowMin", "shotLowMax", "shotHighMin", "shotHighMax", "shotHeadingToleranceDeg"}) ini.remove(key);
    QString sel;
    for (int i = 0; i < 13; ++i) if (chkPt_[i]->isChecked()) sel += QChar('A' + i);
    ini.setValue("points", sel);
    for (int k = 1; k <= 7; ++k)
        ini.setValue(QStringLiteral("clock%1").arg(k), comboClock_[k]->currentData().toInt());
}

} // namespace fira::ui

