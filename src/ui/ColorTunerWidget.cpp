/// @file ColorTunerWidget.cpp
/// @brief HSI 颜色阈值调参页实现 — 替代原版 MFC CPropColor
/// @date 2026-07-08

#include "ColorTunerWidget.hpp"
#include "HsiColorWidgets.hpp"
#include "ZoomSampleWidget.hpp"
#include "core/Log.hpp"
#include "vision/VisionEngine.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QButtonGroup>
#include <QMessageBox>
#include <QPolygon>
#include <cmath>
#include <algorithm>
#include <vector>

namespace fira::ui {

ColorTunerWidget::ColorTunerWidget(QWidget* parent) : QWidget(parent) {
    // 布局照老版"采色"页（IDD_PROPPAGE_COLOR, 235×329）三段式：
    //   段1: [item对象组框] [放大采样区] [放大/采样/清零 竖排按钮]
    //   段2: [HSI色盘] [I直方图 + 颜色测试（单帧）+ 实时显示时进行测试]
    //   段3: 6 行阈值（H低/H高/S低/S高/I低/I高：标签+编辑框+滚动条）
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->setSpacing(6);

    // ══ 段1：对象选择 + 放大采样区 + 操作按钮 ══
    auto* row1 = new QHBoxLayout;

    // item 组框（原 GROUPBOX "item"，8 个单选：TEAM/MEM1-5/BALL/OPP）
    auto* objGroup = new QGroupBox(QStringLiteral("对象"));
    auto* objLayout = new QVBoxLayout;
    objLayout->setSpacing(1);
    objLayout->setContentsMargins(6, 4, 6, 4);
    auto* objBtnGroup = new QButtonGroup(this);
    objBtnGroup->setExclusive(true);
    radioTeam_  = new QRadioButton("TEAM");
    radioMemb1_ = new QRadioButton("MEM1");
    radioMemb2_ = new QRadioButton("MEM2");
    radioMemb3_ = new QRadioButton("MEM3");
    radioMemb4_ = new QRadioButton("MEM4");
    radioMemb5_ = new QRadioButton("MEM5");
    radioBall_  = new QRadioButton("BALL");
    radioOpp_   = new QRadioButton("OPP");
    radioTeam_->setChecked(true);
    for (auto* r : {radioTeam_, radioMemb1_, radioMemb2_, radioMemb3_,
                    radioMemb4_, radioMemb5_, radioBall_, radioOpp_}) {
        objBtnGroup->addButton(r);
        objLayout->addWidget(r);
    }
    objGroup->setLayout(objLayout);
    row1->addWidget(objGroup);

    // 放大采样区（原 IDC_STATIC_ZOOM_AREA 100×100）
    zoomArea_ = new ZoomSampleWidget;
    zoomArea_->setFixedSize(150, 150);
    row1->addWidget(zoomArea_);

    // 竖排按钮（原 放大/采样/清零）
    auto* row1Btns = new QVBoxLayout;
    enlargeBtn_ = new QPushButton(QStringLiteral("放大"));
    sampleBtn_  = new QPushButton(QStringLiteral("采样"));
    cleanBtn_   = new QPushButton(QStringLiteral("清零"));
    row1Btns->addStretch();
    row1Btns->addWidget(enlargeBtn_);
    row1Btns->addWidget(sampleBtn_);
    row1Btns->addWidget(cleanBtn_);
    // 防呆命名(2026-07-16 用户要求: 傻瓜都能听懂)。旧名"累加采样/并集模式"含义
    // 反直觉——"累加"实际是离散多记, "并集"才是合并——按行为直白重命名:
    //   多点分记 = 每采一次单独记一小格(格与格之间的杂色不会被误收)
    //   合并扩大 = 每采一次把范围撑大一圈(省事, 但两团颜色中间的杂色会被吞)
    accumulateCheck_ = new QCheckBox(QStringLiteral("多点分记"));
    accumulateCheck_->setToolTip(QStringLiteral(
        "勾上后：每采一次，就单独记一小格颜色（最多10格），格与格之间的杂色不算数。\n"
        "用途：光照不均时，亮处点一下、暗处点一下，各记各的，互不污染。\n"
        "用法：先不勾采一次打底，再勾上，依次点亮处/暗处。"));
    row1Btns->addWidget(accumulateCheck_);
    unionModeCheck_ = new QCheckBox(QStringLiteral("合并扩大"));
    unionModeCheck_->setToolTip(QStringLiteral(
        "勾上后：每采一次，就把颜色范围撑大一圈（只增不减），一个范围包住所有采过的点。\n"
        "省事，但两团颜色中间的杂色也会被包进来——追求精准请用「多点分记」。\n"
        "采烂了点\"清零\"重来。"));
    row1Btns->addWidget(unionModeCheck_);
    undoBtn_ = new QPushButton(QStringLiteral("撤销采样"));
    undoBtn_->setToolTip(QStringLiteral("退回上一次采样前的阈值（误采/采到别的颜色后回退，可连点多级）"));
    row1Btns->addWidget(undoBtn_);
    // (原"互换黄蓝"按钮 2026-07-15 移除: 功能耦合进「队色(发射频率)」单选,
    //  切频率时自动对调 TEAM↔OPP 阈值——防漏防错, 见 setTeamIsYellow)
    row1Btns->addStretch();
    row1->addLayout(row1Btns);
    row1->addStretch();
    layout->addLayout(row1);

    // ══ 段2：HSI 色盘 + I 直方图/测试按钮 ══
    auto* row2 = new QHBoxLayout;
    hsiWheel_ = new HsiWheelWidget(200);
    row2->addWidget(hsiWheel_);

    auto* row2Right = new QVBoxLayout;
    histogram_ = new IntensityHistogramWidget(200, 55);
    row2Right->addWidget(histogram_);
    btnColorTest_ = new QPushButton(QStringLiteral("颜色测试（单帧）"));
    btnColorTest_->setEnabled(false);   // 原版同样 WS_DISABLED（整帧过滤显示未移植）
    btnColorTest_->setToolTip(QStringLiteral("整帧阈值过滤显示——功能待移植"));
    row2Right->addWidget(btnColorTest_);
    colorTestCheck_ = new QCheckBox(QStringLiteral("实时显示时进行测试"));
    colorTestCheck_->setEnabled(false); // 原版同样 WS_DISABLED
    row2Right->addWidget(colorTestCheck_);
    row2Right->addStretch();
    row2->addLayout(row2Right);
    row2->addStretch();
    layout->addLayout(row2);

    // ══ 段3：HSI 阈值 6 行（标签+编辑框+滚动条，照原版列序）══
    auto* threshGrid = new QGridLayout;
    threshGrid->setSpacing(3);

    auto makeRow = [&](const QString& label, int row,
                       QScrollBar*& scroll, QLineEdit*& edit,
                       int min, int max, int def) {
        threshGrid->addWidget(new QLabel(label), row, 0);
        edit = new QLineEdit(QString::number(def));
        edit->setFixedWidth(46);
        threshGrid->addWidget(edit, row, 1);
        scroll = new QScrollBar(Qt::Horizontal);
        scroll->setRange(min, max);
        scroll->setValue(def);
        scroll->setMinimumWidth(120);
        threshGrid->addWidget(scroll, row, 2);
    };

    makeRow(QStringLiteral("H低"), 0, scrollHMin_, editHMin_, 0, 3600, 0);
    makeRow(QStringLiteral("H高"), 1, scrollHMax_, editHMax_, 0, 3600, 3600);
    makeRow(QStringLiteral("S低"), 2, scrollSMin_, editSMin_, 0, 100, 0);
    makeRow(QStringLiteral("S高"), 3, scrollSMax_, editSMax_, 0, 100, 100);
    makeRow(QStringLiteral("I低"), 4, scrollIMin_, editIMin_, 0, 255, 0);
    makeRow(QStringLiteral("I高"), 5, scrollIMax_, editIMax_, 0, 255, 255);
    layout->addLayout(threshGrid);
    layout->addStretch();

    // Connections
    for (auto* r : {radioTeam_, radioMemb1_, radioMemb2_, radioMemb3_,
                    radioMemb4_, radioMemb5_, radioBall_, radioOpp_})
        connect(r, &QRadioButton::toggled, this, &ColorTunerWidget::onObjectChanged);

    for (auto* s : {scrollHMin_, scrollHMax_, scrollSMin_, scrollSMax_, scrollIMin_, scrollIMax_})
        connect(s, &QScrollBar::valueChanged, this, &ColorTunerWidget::onScrollChanged);

    for (auto* e : {editHMin_, editHMax_, editSMin_, editSMax_, editIMin_, editIMax_})
        connect(e, &QLineEdit::editingFinished, this, &ColorTunerWidget::onEditChanged);

    connect(colorTestCheck_, &QCheckBox::toggled, this, &ColorTunerWidget::onColorTestToggled);
    connect(sampleBtn_, &QPushButton::clicked, this, &ColorTunerWidget::onSampleClicked);
    connect(enlargeBtn_, &QPushButton::clicked, this, &ColorTunerWidget::onEnlargeClicked);
    connect(cleanBtn_, &QPushButton::clicked, this, &ColorTunerWidget::onCleanClicked);
    connect(undoBtn_,  &QPushButton::clicked, this, &ColorTunerWidget::onUndoClicked);

    refreshHsiDisplays();
}

void ColorTunerWidget::setFrame(const cv::Mat& bgr) {
    lastFrame_ = bgr;   // 浅拷贝引用即可；"放大"按钮抓取时才 clone
}

// ── 颜色阈值持久化（原版"另存/加载"，存 8×6 的 HSI 阈值表）──
bool ColorTunerWidget::saveThresholds(const QString& path) const {
    cv::FileStorage fs(path.toStdString(), cv::FileStorage::WRITE);
    if (!fs.isOpened()) return false;
    cv::Mat m(kNumObjectTypes, 6, CV_32S);
    for (int o = 0; o < kNumObjectTypes; ++o) {
        m.at<int>(o, 0) = thresholds_[o].h_min;
        m.at<int>(o, 1) = thresholds_[o].h_max;
        m.at<int>(o, 2) = thresholds_[o].s_min;
        m.at<int>(o, 3) = thresholds_[o].s_max;
        m.at<int>(o, 4) = thresholds_[o].i_min;
        m.at<int>(o, 5) = thresholds_[o].i_max;
    }
    fs << "hsi_thresholds" << m;   // 行=对象(TEAM/MEM1-5/BALL/OPP)，列=H低H高S低S高I低I高
    // 保存时的队色: 加载时与当前队色比对, 不符自动对调 TEAM/OPP 行(旧文件无
    // 此字段=按黄队存, 历史约定)。保证"TEAM 行=我方当前色"跨存取恒成立。
    fs << "team_is_yellow" << (teamIsYellow_ ? 1 : 0);
    // 离散附加小盒：每对象一个 extraN 矩阵(N=对象序号，行=盒，列同上6值)。
    // 空则不写——旧版加载器/旧文件天然兼容。
    for (int o = 0; o < kNumObjectTypes; ++o) {
        const auto& ex = thresholds_[o].extra;
        if (ex.empty()) continue;
        cv::Mat em(static_cast<int>(ex.size()), 6, CV_32S);
        for (int b = 0; b < static_cast<int>(ex.size()); ++b) {
            em.at<int>(b, 0) = ex[b].h_min; em.at<int>(b, 1) = ex[b].h_max;
            em.at<int>(b, 2) = ex[b].s_min; em.at<int>(b, 3) = ex[b].s_max;
            em.at<int>(b, 4) = ex[b].i_min; em.at<int>(b, 5) = ex[b].i_max;
        }
        fs << (std::string("extra") + std::to_string(o)) << em;
    }
    return true;
}

bool ColorTunerWidget::loadThresholds(const QString& path) {
    cv::FileStorage fs(path.toStdString(), cv::FileStorage::READ);
    if (!fs.isOpened()) return false;
    cv::Mat m;
    fs["hsi_thresholds"] >> m;
    if (m.rows != kNumObjectTypes || m.cols != 6 || m.type() != CV_32S)
        return false;
    for (int o = 0; o < kNumObjectTypes; ++o) {
        thresholds_[o].h_min = m.at<int>(o, 0);
        thresholds_[o].h_max = m.at<int>(o, 1);
        thresholds_[o].s_min = m.at<int>(o, 2);
        thresholds_[o].s_max = m.at<int>(o, 3);
        thresholds_[o].i_min = m.at<int>(o, 4);
        thresholds_[o].i_max = m.at<int>(o, 5);
        // 离散附加小盒（旧文件无 extraN 字段 → 保持为空，兼容）
        thresholds_[o].extra.clear();
        cv::Mat em;
        fs[std::string("extra") + std::to_string(o)] >> em;
        if (!em.empty() && em.cols == 6 && em.type() == CV_32S) {
            for (int b = 0; b < em.rows; ++b) {
                thresholds_[o].extra.push_back(HsiBox{
                    em.at<int>(b, 0), em.at<int>(b, 1), em.at<int>(b, 2),
                    em.at<int>(b, 3), em.at<int>(b, 4), em.at<int>(b, 5)});
            }
        }
    }
    // 队色对齐: 判定存档朝向(TEAM 行装的是黄还是蓝), 与当前队色不符则对调,
    // 使"TEAM=我方当前色"恒成立。只对齐数据, 不改队色状态本身(队色由
    // 「队色(发射频率)」单选唯一驱动)。
    {
        int fileYellow = 1;
        cv::FileNode tn = fs["team_is_yellow"];
        if (!tn.empty()) fileYellow = static_cast<int>(tn);
        // 色相自证——常开(2026-07-21 真机实锤升级): team_is_yellow 记录的是
        // "保存时单选停在哪", 采色时单选没切对则字段撒谎(TEAM 行装着蓝阈值
        // 却标 yellow) → 之后每次切队色对调方向全反("又检测反了")。
        // 双行色相都清晰命中时以实测色相为准, 字段只在模糊情形(特殊场地色/
        // 跨0°环绕)回退。黄/橙带≈250-1000(0.1°), 蓝/青带≈1600-2800。
        auto hueMid = [](const ColorThreshold& t) { return (t.h_min + t.h_max) / 2; };
        int th = hueMid(thresholds_[static_cast<int>(ObjectType::TEAM)]);
        int oh = hueMid(thresholds_[static_cast<int>(ObjectType::OPP)]);
        bool tBlue = th > 1600 && th < 2800, tYel = th > 250 && th < 1000;
        bool oBlue = oh > 1600 && oh < 2800, oYel = oh > 250 && oh < 1000;
        int hueYellow = -1;   // -1=色相不清晰, 按字段
        if (tBlue && oYel) hueYellow = 0;
        else if (tYel && oBlue) hueYellow = 1;
        if (hueYellow >= 0 && hueYellow != fileYellow) {
            LOGW("UI", "colors.yml 队色字段(%s)与 TEAM 行实测色相(%s)矛盾, "
                 "以色相为准自愈——多半是采色时「队色」单选没切对, 建议重存一次",
                 fileYellow ? "黄" : "蓝", hueYellow ? "黄" : "蓝");
            fileYellow = hueYellow;
        }
        if ((fileYellow != 0) != teamIsYellow_)
            std::swap(thresholds_[static_cast<int>(ObjectType::TEAM)],
                      thresholds_[static_cast<int>(ObjectType::OPP)]);
    }
    updateSlidersFromThreshold();   // 刷新当前对象的滑条/编辑框
    refreshHsiDisplays();
    emit thresholdsChanged(thresholds_);   // 下发视觉引擎
    return true;
}

void ColorTunerWidget::setSelectedRegion(QRect region) {
    selectedRegion_ = region;
    // 老版本拖完选区后需手动点"放大"刷新；这里选完直接放大一次，
    // 省一次点击（选区拖完的下一步必然是放大，无歧义）。
    if (!lastFrame_.empty()) onEnlargeClicked();
}

void ColorTunerWidget::onEnlargeClicked() {
    // 原 OnClickedBtnEnlarge()：从主画面抓一帧静止图到放大区。
    // 有拖选区（原 m_Rect）时放大选区，否则放大整帧。
    if (lastFrame_.empty()) {
        QMessageBox::warning(this, QStringLiteral("警告"),
                             QStringLiteral("还没有图像——请先打开设备开始采集。"));
        return;
    }
    cv::Rect roi(0, 0, lastFrame_.cols, lastFrame_.rows);
    if (selectedRegion_.isValid() && !selectedRegion_.isEmpty()) {
        cv::Rect sel(selectedRegion_.x(), selectedRegion_.y(),
                     selectedRegion_.width(), selectedRegion_.height());
        sel &= roi;   // 夹到图像范围内
        if (sel.width >= 2 && sel.height >= 2) roi = sel;
    }
    zoomArea_->setSourceFrame(lastFrame_(roi).clone());
}

void ColorTunerWidget::onCleanClicked() {
    // 清零 = 清空【当前颜色对象】的全部采样值：阈值归全 0(什么都不匹配)，
    // 该颜色识别失效，等待重新采样。清零前先存快照——手滑点了可用"撤销采样"救回。
    // (原 MFC OnClickedBtnClean 只刷新放大区+清点标记，功能太弱且名字误导，已按需重定义)
    undoStack_.push_back(thresholds_);
    if (undoStack_.size() > 30) undoStack_.erase(undoStack_.begin());
    thresholds_[currentObject()] = ColorThreshold{0, 0, 0, 0, 0, 0};
    updateSlidersFromThreshold();
    emit thresholdsChanged(thresholds_);   // 立即下发视觉引擎
    refreshHsiDisplays();
    // 保留原有：刷新放大区 + 清采样点标记
    if (!lastFrame_.empty()) zoomArea_->setSourceFrame(lastFrame_);
    zoomArea_->clearPoints();
}

void ColorTunerWidget::onUndoClicked() {
    // 撤销上一次采样：退回到那次采样【之前】的整张阈值表。可连点多级。
    if (undoStack_.empty()) return;  // 无历史可退
    thresholds_ = undoStack_.back();
    undoStack_.pop_back();
    updateSlidersFromThreshold();
    emit thresholdsChanged(thresholds_);   // 立即下发视觉引擎
    refreshHsiDisplays();
}

// ── 队色驱动的黄蓝对调(2026-07-15, 取代独立"互换黄蓝"按钮) ──
// 「队色(发射频率)」单选切换时 MainWindow 调 setTeamIsYellow():
// 频率/阈值/画面标注三处一键同步——此前三步手动、忘点互换=全场识别反色。
void ColorTunerWidget::setTeamIsYellow(bool yellow) {
    if (yellow == teamIsYellow_) return;
    teamIsYellow_ = yellow;
    swapTeamOppRows();
}

void ColorTunerWidget::swapTeamOppRows() {
    // TEAM(我方主色)与 OPP(对手主色)整行对调, 含附加小盒。
    // 走 undoStack_ 以便误操作可撤销; 队色再切回来同样能换回。
    undoStack_.push_back(thresholds_);
    std::swap(thresholds_[static_cast<int>(ObjectType::TEAM)],
              thresholds_[static_cast<int>(ObjectType::OPP)]);
    updateSlidersFromThreshold();
    emit thresholdsChanged(thresholds_);   // 立即下发视觉引擎
    refreshHsiDisplays();
}

void ColorTunerWidget::refreshHsiDisplays() {
    hsiWheel_->setThresholds(thresholds_);
    hsiWheel_->setCurrentObject(currentObject());
    const auto& t = thresholds_[currentObject()];
    histogram_->setThreshold(t.i_min, t.i_max);
}

// ═══════════════════════════════════════════════════════════════
//  采样分析 — 原 CPropColor::ColorAnalyse() line 584-639
//  ============
//  遍历放大区所选多边形（WINDING 填充规则，同原 CRgn）内的源图像素，
//  转 HSI 后：
//   - 画到色盘 (100 + S·cos H, 100 + S·sin H)（原 line 626）
//   - 统计 I 直方图 yi[I]++（原 line 620）
//  与老版本的差异：老版本在"新采样"开启后每次调阈值都重跑本函数，那是
//  因为它直接往控件 DC 上画、刷新色盘后点就没了；Qt 版采样点保存在
//  HsiWheelWidget 成员里随 paintEvent 重绘，分析一次即可。
// ═══════════════════════════════════════════════════════════════
void ColorTunerWidget::analyzeSample() {
    if (zoomArea_->pointCount() < 3) {
        QMessageBox::warning(this, QStringLiteral("警告"),
                             QStringLiteral("请选择至少3个范围点！"));
        return;
    }
    if (lastFrame_.empty()) return;

    // ── 从实时帧采样（而非 zoom 快照）──
    // 老代码用 zoomArea_->sourceFrame()——那是点"放大"时的快照。
    // 用户切换光照后 zoom 区不变，采样永远读同一帧 → 阈值被"写死"。
    // 修正：多边形顶点存的是 zoom 区坐标，加回 ROI 偏移映射到 lastFrame_ 全帧坐标。
    cv::Rect roi(0, 0, lastFrame_.cols, lastFrame_.rows);
    if (selectedRegion_.isValid() && !selectedRegion_.isEmpty()) {
        cv::Rect sel(selectedRegion_.x(), selectedRegion_.y(),
                     selectedRegion_.width(), selectedRegion_.height());
        sel &= roi;
        if (sel.width >= 2 && sel.height >= 2) roi = sel;
    }

    auto poly = zoomArea_->polygonInSource();
    QPolygon qpoly;
    for (const auto& p : poly) qpoly << QPoint(roi.x + p.x, roi.y + p.y);
    QRect bounds = qpoly.boundingRect().intersected(QRect(0, 0, lastFrame_.cols, lastFrame_.rows));

    std::vector<QPointF> wheelPts;
    std::array<int, 256> yi{};
    std::vector<int> hVals;
    int sLo = 100, sHi = 0, iLo = 255, iHi = 0;
    for (int y = bounds.top(); y <= bounds.bottom(); ++y) {
        const cv::Vec3b* row = lastFrame_.ptr<cv::Vec3b>(y);
        for (int x = bounds.left(); x <= bounds.right(); ++x) {
            if (!qpoly.containsPoint(QPoint(x, y), Qt::WindingFill)) continue;
            int h, s, i;
            fira::VisionEngine::rgbToHSI(row[x][2], row[x][1], row[x][0], h, s, i);
            double hRad = h * fira::PI / 1800.0;   // 0.1度 → 弧度（原 line 618）
            wheelPts.emplace_back(100.0 + s * std::cos(hRad),
                                  100.0 + s * std::sin(hRad));
            if (i >= 0 && i < 256) yi[i]++;
            hVals.push_back(h);
            sLo = std::min(sLo, s); sHi = std::max(sHi, s);
            iLo = std::min(iLo, i); iHi = std::max(iHi, i);
        }
    }
    hsiWheel_->setSamplePoints(std::move(wheelPts));
    histogram_->setHistogram(yi);

    // 采样即自动设当前对象阈值，"采样→检测"一步到位
    applyAutoThreshold(hVals, sLo, sHi, iLo, iHi);
}

// ── 由一组采样像素的 HSI 统计，自动设当前对象阈值（含色相环绕）──
void ColorTunerWidget::applyAutoThreshold(const std::vector<int>& hVals,
                                          int sLo, int sHi, int iLo, int iHi) {
    if (hVals.empty()) return;
    // 每次采样前存快照，供"撤销采样"回退(误采累加后一步步退回)。上限 30 级。
    undoStack_.push_back(thresholds_);
    if (undoStack_.size() > 30) undoStack_.erase(undoStack_.begin());
    auto clampi = [](int v, int lo, int hi) { return std::max(lo, std::min(hi, v)); };
    // 色相环绕感知：朴素跨度 >180° 说明跨 0°，改用移位后的范围
    int naiveMin = 3600, naiveMax = 0;
    for (int hv : hVals) { naiveMin = std::min(naiveMin, hv); naiveMax = std::max(naiveMax, hv); }
    int hLo, hHi;
    if (naiveMax - naiveMin <= 1800) {
        hLo = naiveMin; hHi = naiveMax;
    } else {
        int wMin = 1 << 30, wMax = -(1 << 30);
        for (int hv : hVals) { int v = hv > 1800 ? hv - 3600 : hv;
            wMin = std::min(wMin, v); wMax = std::max(wMax, v); }
        hLo = (wMin + 3600) % 3600; hHi = (wMax + 3600) % 3600;
    }
    int obj = currentObject();
    ColorThreshold& t = thresholds_[obj];

    // 色相 H 余量：黄条(TEAM)受光照色温漂移最大——暗处黄→暗橙，色相能漂 20°+，
    // 所以给 ±22°；其余颜色色相稳定，±7° 足够。
    const bool isTeam = (obj == static_cast<int>(ObjectType::TEAM));
    const int hMargin = isTeam ? 220 : 70;   // tenths of degree
    hLo = (hLo - hMargin + 3600) % 3600;
    hHi = (hHi + hMargin) % 3600;

    // 阈值由采样块实测的 S/I 范围 + 余量定，而不是写死一条宽带。
    // 写死 S≥30/I≥25 会把灰场地、暗背景全吃成目标色，掩码碎成上千噪点、
    // 混进十几个假块跟真车抢识别 → 五车忽有忽无地闪。实测带能把噪声挡在外面。
    //
    // I(亮度)余量：黄条(TEAM)是孤立的大色块，不挨黑色条，可以尽量放宽。
    // MEMB1/MEMB2(紫/绿)是车号识别点，紧挨着标签上的黑色条(三条竖条
    // [色|黄|黑] 结构)——I 放太宽会把"色/黑交界处"的过渡像素时而判成色、
    // 时而判成黑，导致识别忽有忽无(闪)，越靠近黑条的色越容易中招。所以
    // 紫/绿只给中等余量，别跟 TEAM 一样猛。
    // 挡背景靠的是 S 下限(灰场低饱和)而非 I，放宽 I 不会吃进背景。
    // OPP/BALL 不参与车号解码，维持原本的紧余量。
    const bool isIdDot = (obj == static_cast<int>(ObjectType::MEMB1)) ||
                        (obj == static_cast<int>(ObjectType::MEMB2));
    const int iMargin = isTeam ? 50 : (isIdDot ? 22 : 12);
    const int sMargin = isTeam ? 20 : (isIdDot ? 12 : 8);
    // 本次采样算出的候选阈值
    const int candHmin = hLo,                          candHmax = hHi;
    const int candSmin = clampi(sLo - sMargin, 0, 100), candSmax = 100;
    const int candImin = clampi(iLo - iMargin, 0, 255), candImax = clampi(iHi + iMargin, 0, 255);

    // 主盒是否为"空"（清零后的全 0 状态）——什么都不匹配，视为该对象还没采过色
    const bool mainEmpty = (t.h_min == 0 && t.h_max == 0 &&
                            t.s_min == 0 && t.s_max == 0 &&
                            t.i_min == 0 && t.i_max == 0);

    // 两开关各自独立生效(2026-07-20 真机采色实锤修复: 旧逻辑"合并扩大"分支要求
    // "多点分记"同时勾着才走——只勾"合并扩大"时静默掉进覆盖分支, 每采一次把范围
    // 替换成当前点的范围, 与提示文字"撑大一圈"相悖)。同时勾选时以合并扩大为准。
    const bool unionMode = unionModeCheck_ && unionModeCheck_->isChecked();
    const bool accum     = accumulateCheck_ && accumulateCheck_->isChecked();
    if (unionMode && !mainEmpty) {
        // ── 合并扩大：把本次采样【并进主盒】，范围只增不减(连续扩大) ──
        t.h_min = std::min(t.h_min, candHmin); t.h_max = std::max(t.h_max, candHmax);
        t.s_min = std::min(t.s_min, candSmin); t.s_max = std::max(t.s_max, candSmax);
        t.i_min = std::min(t.i_min, candImin); t.i_max = std::max(t.i_max, candImax);
    } else if (accum && !mainEmpty) {
        // ── 多点分记：追加一个独立小盒，盒间空隙不匹配(不吞中间无关色) ──
        // 匹配 = 主盒或任一小盒命中。上限 10 盒，满了删最旧。
        t.extra.push_back(HsiBox{candHmin, candHmax, candSmin, candSmax, candImin, candImax});
        if (t.extra.size() > 10) t.extra.erase(t.extra.begin());
    } else {
        // 覆盖。两种情况走这里：
        //  1) 两开关都没勾 —— 覆盖=整个颜色重来，连离散小盒一起清掉；
        //  2) 勾了开关但主盒是空的(清零后第一次采样) —— 本次写主盒打底，
        //     避免和该对象遗留的旧阈值/旧颜色并存(小盒保留)。
        t.h_min = candHmin; t.h_max = candHmax;
        t.s_min = candSmin; t.s_max = candSmax;   // 饱和上限放开：比样本更艳仍是目标色
        t.i_min = candImin; t.i_max = candImax;   // I 下/上限=实测±余量：挡暗背景/高光
        if (!accum && !unionMode)
            t.extra.clear();
    }
    updateSlidersFromThreshold();          // 同步滑条/编辑框
    emit thresholdsChanged(thresholds_);   // 立即下发视觉引擎
    refreshHsiDisplays();
}

// ── 单击采样：先从小块(21×21)取"大概是哪个颜色"，再扫全画面收集所有
//    同色像素来定最终阈值——不管当天光照/色偏如何，只要画面里那个颜色
//    实际存在（哪怕 5 辆车亮暗不一），扫全帧都能把它们的真实色相/饱和度/
//    亮度分布收全，阈值自动跟着当前这一帧的实际情况走，不再只认点到的
//    那一块。免拖选。
void ColorTunerWidget::sampleAround(QPoint srcPixel) {
    if (lastFrame_.empty()) return;
    constexpr int kHalf = 10;   // 21×21 patch — 只用来估个大概色相中心
    std::vector<int> seedH;
    for (int dy = -kHalf; dy <= kHalf; ++dy) {
        int y = srcPixel.y() + dy;
        if (y < 0 || y >= lastFrame_.rows) continue;
        const cv::Vec3b* row = lastFrame_.ptr<cv::Vec3b>(y);
        for (int dx = -kHalf; dx <= kHalf; ++dx) {
            int x = srcPixel.x() + dx;
            if (x < 0 || x >= lastFrame_.cols) continue;
            int h, s, i;
            fira::VisionEngine::rgbToHSI(row[x][2], row[x][1], row[x][0], h, s, i);
            seedH.push_back(h);
        }
    }
    if (seedH.empty()) return;
    std::sort(seedH.begin(), seedH.end());
    int h0 = seedH[seedH.size() / 2];   // 中位数色相，抗个别噪声点

    // 全画面扫描：收集与 h0 色相相近（±30°内，排除灰暗场地用 S/I 门槛）的
    // 所有像素，用它们的真实分布算阈值——覆盖场上所有同色目标，不管亮暗。
    constexpr int kWideWindow = 300;   // 30° (0.1度单位)
    std::vector<int> hVals;
    int sLo = 100, sHi = 0, iLo = 255, iHi = 0;
    for (int y = 0; y < lastFrame_.rows; ++y) {
        const cv::Vec3b* row = lastFrame_.ptr<cv::Vec3b>(y);
        for (int x = 0; x < lastFrame_.cols; ++x) {
            int h, s, i;
            fira::VisionEngine::rgbToHSI(row[x][2], row[x][1], row[x][0], h, s, i);
            if (s < 20 || i < 20) continue;           // 排灰暗场地/黑条
            int diff = std::abs(h - h0);
            if (diff > 1800) diff = 3600 - diff;       // 色相环绕最短距离
            if (diff > kWideWindow) continue;
            hVals.push_back(h);
            sLo = std::min(sLo, s); sHi = std::max(sHi, s);
            iLo = std::min(iLo, i); iHi = std::max(iHi, i);
        }
    }
    if (hVals.empty()) { hVals = seedH; }   // 兜底：全帧没扫到就退回局部块
    applyAutoThreshold(hVals, sLo, sHi, iLo, iHi);
}

int ColorTunerWidget::currentObject() const {
    if (radioTeam_->isChecked())  return static_cast<int>(ObjectType::TEAM);
    if (radioMemb1_->isChecked()) return static_cast<int>(ObjectType::MEMB1);
    if (radioMemb2_->isChecked()) return static_cast<int>(ObjectType::MEMB2);
    if (radioMemb3_->isChecked()) return static_cast<int>(ObjectType::MEMB3);
    if (radioMemb4_->isChecked()) return static_cast<int>(ObjectType::MEMB4);
    if (radioMemb5_->isChecked()) return static_cast<int>(ObjectType::MEMB5);
    if (radioBall_->isChecked())  return static_cast<int>(ObjectType::BALL);
    return static_cast<int>(ObjectType::OPP);
}

void ColorTunerWidget::onObjectChanged() {
    // 切换颜色对象时自动取消累加：新颜色先"覆盖打底"，避免第一下就并进旧范围撑宽
    if (accumulateCheck_) accumulateCheck_->setChecked(false);
    updateSlidersFromThreshold();
    refreshHsiDisplays();
}
void ColorTunerWidget::onScrollChanged() {
    updateFromSliders();
    refreshHsiDisplays();
}

void ColorTunerWidget::onEditChanged() {
    int obj = currentObject();
    thresholds_[obj].h_min = editHMin_->text().toInt();
    thresholds_[obj].h_max = editHMax_->text().toInt();
    thresholds_[obj].s_min = editSMin_->text().toInt();
    thresholds_[obj].s_max = editSMax_->text().toInt();
    thresholds_[obj].i_min = editIMin_->text().toInt();
    thresholds_[obj].i_max = editIMax_->text().toInt();
    emit thresholdsChanged(thresholds_);
    refreshHsiDisplays();
}

void ColorTunerWidget::updateFromSliders() {
    int obj = currentObject();
    auto& t = thresholds_[obj];
    t.h_min = scrollHMin_->value(); editHMin_->setText(QString::number(t.h_min));
    t.h_max = scrollHMax_->value(); editHMax_->setText(QString::number(t.h_max));
    t.s_min = scrollSMin_->value(); editSMin_->setText(QString::number(t.s_min));
    t.s_max = scrollSMax_->value(); editSMax_->setText(QString::number(t.s_max));
    t.i_min = scrollIMin_->value(); editIMin_->setText(QString::number(t.i_min));
    t.i_max = scrollIMax_->value(); editIMax_->setText(QString::number(t.i_max));
    emit thresholdsChanged(thresholds_);
}

void ColorTunerWidget::updateSlidersFromThreshold() {
    int obj = currentObject();
    auto& t = thresholds_[obj];

    // 批量设滑条时阻断 valueChanged 信号，防止 onScrollChanged ->
    // updateFromSliders 在滑条只设到一半时把残留旧值写回 thresholds_，
    // 造成数据损坏和信号死循环（最终闪退）。
    scrollHMin_->blockSignals(true);
    scrollHMax_->blockSignals(true);
    scrollSMin_->blockSignals(true);
    scrollSMax_->blockSignals(true);
    scrollIMin_->blockSignals(true);
    scrollIMax_->blockSignals(true);

    scrollHMin_->setValue(t.h_min); editHMin_->setText(QString::number(t.h_min));
    scrollHMax_->setValue(t.h_max); editHMax_->setText(QString::number(t.h_max));
    scrollSMin_->setValue(t.s_min); editSMin_->setText(QString::number(t.s_min));
    scrollSMax_->setValue(t.s_max); editSMax_->setText(QString::number(t.s_max));
    scrollIMin_->setValue(t.i_min); editIMin_->setText(QString::number(t.i_min));
    scrollIMax_->setValue(t.i_max); editIMax_->setText(QString::number(t.i_max));

    scrollHMin_->blockSignals(false);
    scrollHMax_->blockSignals(false);
    scrollSMin_->blockSignals(false);
    scrollSMax_->blockSignals(false);
    scrollIMin_->blockSignals(false);
    scrollIMax_->blockSignals(false);
}

void ColorTunerWidget::onColorTestToggled(bool checked) {
    // Emit signal to toggle color test mode in the vision engine
    (void)checked;
}

void ColorTunerWidget::onSampleClicked() {
    // 原 OnBnClickedBtnNewsample()：清直方图 + 执行采样分析。
    // （老版本是"开启采样模式后调阈值自动重跑"，Qt 版采样点持久保存，
    //  点击时执行一次即可，见 analyzeSample() 注释。）
    histogram_->clearHistogram();
    analyzeSample();
}

void ColorTunerWidget::setUiScale(double f) {
    // 等比放大写死尺寸的控件(2026-07-20): 基线值=构造时设计尺寸, 幂等。
    // 三个绘图控件 paintEvent 均按 width()/height() 做 p.scale, 改尺寸即清晰放大。
    zoomArea_->setFixedSize(qRound(150 * f), qRound(150 * f));
    hsiWheel_->setFixedSize(qRound(200 * f), qRound(200 * f));
    histogram_->setFixedSize(qRound(200 * f), qRound(55 * f));
    for (auto* e : {editHMin_, editHMax_, editSMin_, editSMax_, editIMin_, editIMax_})
        if (e) e->setFixedWidth(qRound(46 * f));
}

} // namespace fira::ui
