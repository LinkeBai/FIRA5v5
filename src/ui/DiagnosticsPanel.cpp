/// @file DiagnosticsPanel.cpp
/// @brief UI 诊断面板实现。
#include "ui/DiagnosticsPanel.hpp"
#include "core/Log.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QListWidget>
#include <QTextEdit>
#include <QLabel>
#include <QPushButton>
#include <QColor>

namespace fira::ui {

// 级别常量（不直接写 LogLevel::ERROR，避免 windows.h 的 ERROR 宏污染）
static constexpr int LVL_INFO = static_cast<int>(fira::LogLevel::INFO);
static constexpr int LVL_WARN = static_cast<int>(fira::LogLevel::WARN);
static constexpr int LVL_ERR  = static_cast<int>(fira::LogLevel::ERROR);

// ── 规则表：tag+msg 子串命中 → 中文问题标题 + 建议。先精确后兜底。 ──
static const std::vector<DiagnosticsPanel::Rule>& rules() {
    static const std::vector<DiagnosticsPanel::Rule> R = {
        {"HAL", "init fail",   LVL_ERR,
         "USB340 发射器初始化失败",
         "检查 USB340HID61.dll 是否在 exe 同目录、发射器是否插好、队伍频率是否 402(黄队)；仍失败可加 --simtx 先只测策略"},
        {"HAL", "DLL",         LVL_ERR,
         "USB340 发射器初始化失败",
         "检查 USB340HID61.dll 是否在 exe 同目录、发射器是否插好、队伍频率是否 402(黄队)；仍失败可加 --simtx 先只测策略"},
        {"HAL", "SendAll failed", LVL_WARN,
         "发射指令失败(可能丢帧)",
         "检查 USB 连接/发射器供电；偶发可忽略，持续出现则重插发射器"},
        {"HAL", "SimCamera",   LVL_WARN,
         "正在使用模拟相机(非真机)",
         "大恒相机未连接或 SDK 未装；真机请接好相机后重启程序"},
        {"HAL", "回落",        LVL_WARN,
         "正在使用模拟相机(非真机)",
         "大恒相机未连接或 SDK 未装；真机请接好相机后重启程序"},
        {"HAL", "fallback",    LVL_WARN,
         "正在使用模拟相机(非真机)",
         "大恒相机未连接或 SDK 未装；真机请接好相机后重启程序"},
        {"HAL", "camera",      LVL_ERR,
         "相机错误",
         "检查相机连接/供电/曝光设置；查看画面是否正常"},
        {"HAL", "Daheng",      LVL_ERR,
         "相机错误",
         "检查相机连接/供电/曝光设置；查看画面是否正常"},
        {"HAL", "grab",        LVL_ERR,
         "相机错误",
         "检查相机连接/供电/曝光设置；查看画面是否正常"},
        // ── 2026-07-14 现场诊断规则(对应 MainWindow/Bridge 新增的 WARN/ERROR) ──
        {"HAL", "指令未发送", LVL_WARN,
         "发射器断连——车不会动",
         "USB340 被拔/桥接进程死亡。重插发射器并重启软件；先用手动控制页单车验证"},
        {"HAL", "桥接",       LVL_ERR,
         "发射器桥接进程启动失败",
         "usb340_bridge.exe 不在 exe 目录或被杀毒拦截；确认文件在、加白名单后重启"},
        {"HAL", "READY",      LVL_ERR,
         "发射器初始化失败(DLL/硬件)",
         "USB340HID61.dll 缺失或发射器未插/被别的程序占用；插好后重启软件"},
        {"VISION", "识别到",  LVL_WARN,
         "我方车识别不足——未识别的车不会动",
         "颜色页重采 TEAM 主色与色点；检查光照变化/相机曝光；画面上无圆圈的车即未识别"},
        {"VISION", "球未识别", LVL_WARN,
         "球丢失——决策在用旧球位",
         "颜色页重采 BALL；球被遮挡/滚出视野也会触发"},
        // ── 2026-07-20 标定可见性规则(对应 Calibration::loadGroundMapBin 与
        //    MainWindow 标定加载/手动覆盖的 WARN)。注意顺序: 两条 .stale 规则
        //    必须排在通配 "groundmap.bin" 之前，否则会被兜底条目抢先命中。 ──
        {"VISION", "改名 .stale 失败", LVL_WARN,
         "自动标定表停用失败——重启后会盖掉本次手动标定",
         "groundmap.bin 被其他程序占用。关闭占用程序后手动把它改名或删除，再重启软件；否则重启后自动标定表仍然优先"},
        {"VISION", "已置为 groundmap.bin.stale", LVL_WARN,
         "手动标定已生效，自动标定表已停用(正常流程)",
         "无需处理。需要恢复自动标定时把 groundmap.bin.stale 改回 groundmap.bin 并重启"},
        {"VISION", "groundmap.bin", LVL_WARN,
         "自动标定表(groundmap.bin)损坏/不匹配——已忽略",
         "文件截断/魔数/版本/尺寸不符。重跑 tools/auto_calib/auto_calib.py --deploy 重新烘焙部署；本次启动已回落手动yml或无标定(看状态栏)"},
        {"VISION", "标定来源=无", LVL_WARN,
         "无任何标定——坐标为像素级近似，定位会偏",
         "跑一次自动标定(--deploy 部署 groundmap.bin)，或在标定页手动标定生成 calibration.yml 后重启"},
        {"VISION", "",         LVL_ERR,
         "视觉处理异常",
         "检查图像源与标定参数；可能标定/输入图像异常"},
        {"STRATEGY", "",       LVL_WARN,
         "策略配置告警",
         "见日志原文(参数档缺失/配置无效等)；不影响忠实默认行为"},
        {"STRATEGY", "",       LVL_ERR,
         "策略执行异常",
         "记录当前帧号，回看该帧车/球数据；可能输入数据异常"},
        // 兜底：任意未命中的 ERROR
        {"", "",               LVL_ERR,
         "未分类错误",
         "见原始日志文本，附帧号定位"},
    };
    return R;
}

QString DiagnosticsPanel::snapshotText(int tailChars) const {
    QString s;
    s += QStringLiteral("== 问题卡片 ==\n");
    if (cards_ && cards_->count() > 0) {
        for (int i = 0; i < cards_->count(); ++i)
            s += cards_->item(i)->text() + "\n";
    } else {
        s += QStringLiteral("(无问题卡片)\n");
    }
    s += QStringLiteral("\n== 原始 WARN/ERROR 日志尾 ==\n");
    QString raw = rawLog_ ? rawLog_->toPlainText() : QString();
    if (raw.size() > tailChars) raw = raw.right(tailChars);
    s += raw.isEmpty() ? QStringLiteral("(无)") : raw;
    return s;
}

// INFO 里挑出用于状态栏提示的"就绪"事件（不做卡片）。
static bool isReadyInfo(const QString& tag, const QString& msg) {
    return tag.contains("HAL") && msg.contains("USB340 init ok");
}

DiagnosticsPanel::DiagnosticsPanel(QWidget* parent) : QWidget(parent) {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    // 顶部状态栏 + 清空按钮
    auto* top = new QHBoxLayout;
    status_ = new QLabel(QStringLiteral("✅ 运行正常"));
    status_->setStyleSheet("font-weight:bold;");
    btnClear_ = new QPushButton(QStringLiteral("清空"));
    btnClear_->setFixedHeight(24);
    top->addWidget(status_);
    top->addStretch();
    top->addWidget(btnClear_);
    root->addLayout(top);

    // 上半区：问题卡片
    root->addWidget(new QLabel(QStringLiteral("问题诊断")));
    cards_ = new QListWidget;
    cards_->setWordWrap(true);
    cards_->setSelectionMode(QAbstractItemView::NoSelection);
    root->addWidget(cards_, /*stretch=*/2);

    // 下半区：实时日志流（INFO 及以上，含每帧 zone/球位/HAL 状态的"心跳"）
    root->addWidget(new QLabel(QStringLiteral("实时日志(INFO 及以上)")));
    rawLog_ = new QTextEdit;
    rawLog_->setReadOnly(true);
    rawLog_->document()->setMaximumBlockCount(200);  // 只保留最近 ~200 行
    root->addWidget(rawLog_, /*stretch=*/1);

    connect(btnClear_, &QPushButton::clicked, this, &DiagnosticsPanel::onClear);

    // 观察者回调（非 GUI 线程）→ emit 信号 → QueuedConnection → onLog(GUI 线程)
    connect(this, &DiagnosticsPanel::logArrived,
            this, &DiagnosticsPanel::onLog, Qt::QueuedConnection);

    fira::Log::setObserver(
        [this](fira::LogLevel level, const char* tag, const char* msg) {
            emit logArrived(static_cast<int>(level),
                            QString::fromUtf8(tag ? tag : "-"),
                            QString::fromUtf8(msg ? msg : ""));
        });
}

DiagnosticsPanel::~DiagnosticsPanel() {
    fira::Log::setObserver(nullptr);  // 防悬垂：反注册后回调不再引用 this
}

const DiagnosticsPanel::Rule*
DiagnosticsPanel::match(int level, const QString& tag, const QString& msg) const {
    for (const auto& r : rules()) {
        if (level < r.level) continue;
        if (r.tagSub && *r.tagSub && !tag.contains(QString::fromUtf8(r.tagSub))) continue;
        if (r.msgSub && *r.msgSub && !msg.contains(QString::fromUtf8(r.msgSub))) continue;
        return &r;
    }
    return nullptr;
}

void DiagnosticsPanel::onLog(int level, QString tag, QString msg) {
    // 实时日志流：INFO 及以上都进下半区，让面板始终有"心跳"内容(zone/球位/HAL 状态在滚)；
    // DEBUG(每车角色等)太密，不进面板(仍在大日志文件里)。
    if (level >= LVL_INFO) {
        const QString lvlName = (level >= LVL_ERR)  ? QStringLiteral("ERROR")
                              : (level >= LVL_WARN) ? QStringLiteral("WARN")
                                                    : QStringLiteral("INFO");
        rawLog_->append(QStringLiteral("[%1] [%2] %3").arg(lvlName, tag, msg));
    }

    // 状态栏"就绪"提示（INFO 级），INFO 不出问题卡片
    if (level < LVL_WARN) {
        if (isReadyInfo(tag, msg)) {
            status_->setText(QStringLiteral("✅ 发射器就绪"));
        }
        return;
    }

    if (level >= LVL_ERR) ++errorCount_;

    // 匹配规则 → 问题卡片
    const Rule* r = match(level, tag, msg);
    if (!r) { updateStatus(); return; }

    const QString title = QString::fromUtf8(r->title);
    const QString advice = QString::fromUtf8(r->advice);
    const bool isErr = (level >= LVL_ERR);

    // 连续同一问题去重计数
    if (lastCardItem_ && lastCardKey_ == title) {
        ++lastCardCount_;
        lastCardItem_->setText(
            QStringLiteral("%1 问题：%2  ×%3\n建议：%4\n[%5] %6")
                .arg(isErr ? QStringLiteral("⚠") : QStringLiteral("⚠"),
                     title).arg(lastCardCount_)
                .arg(advice, tag, msg));
    } else {
        auto* item = new QListWidgetItem(
            QStringLiteral("%1 问题：%2\n建议：%3\n[%4] %5")
                .arg(QStringLiteral("⚠"), title, advice, tag, msg));
        item->setBackground(isErr ? QColor(255, 220, 220)   // ERROR 红底
                                  : QColor(255, 235, 200));  // WARN 橙底
        item->setForeground(QColor(30, 30, 30));
        cards_->addItem(item);
        cards_->scrollToBottom();
        lastCardItem_ = item;
        lastCardKey_ = title;
        lastCardCount_ = 1;
    }

    updateStatus();
}

void DiagnosticsPanel::updateStatus() {
    if (errorCount_ > 0) {
        status_->setText(QStringLiteral("❌ %1 个问题").arg(errorCount_));
        status_->setStyleSheet("font-weight:bold; color:#c0392b;");
    } else {
        status_->setText(QStringLiteral("✅ 运行正常"));
        status_->setStyleSheet("font-weight:bold; color:#27ae60;");
    }
    emit errorCountChanged(errorCount_);
}

void DiagnosticsPanel::onClear() {
    cards_->clear();
    rawLog_->clear();
    lastCardItem_ = nullptr;
    lastCardKey_.clear();
    lastCardCount_ = 0;
    errorCount_ = 0;
    updateStatus();
}

} // namespace fira::ui
