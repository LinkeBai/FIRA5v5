#pragma once
/// @file DiagnosticsPanel.hpp
/// @brief UI 诊断面板 — 实时把统一日志里的 WARN/ERROR 翻译成"人话问题+解决建议"。
/// @date 2026-07-12
///
/// 线程安全：Log::setObserver 的回调在视觉/pipeline 线程触发，回调里**只** emit
/// logArrived 信号（跨线程 emit 安全），经 Qt::QueuedConnection 投递到 GUI 线程的
/// onLog 槽再更新控件——绝不在回调里直接碰 Qt 控件。

#include <QWidget>
#include <QString>
#include <vector>

class QVBoxLayout;
class QListWidget;
class QListWidgetItem;
class QTextEdit;
class QLabel;
class QPushButton;

namespace fira::ui {

class DiagnosticsPanel : public QWidget {
    Q_OBJECT
public:
    explicit DiagnosticsPanel(QWidget* parent = nullptr);
    ~DiagnosticsPanel() override;

    struct Rule {
        const char* tagSub;   // tag 子串（nullptr/"" = 任意）
        const char* msgSub;   // msg 子串（nullptr/"" = 任意）
        int         level;    // 匹配的最低级别（int(LogLevel)）
        const char* title;    // 问题标题（中文）
        const char* advice;   // 解决建议（中文）
    };

    /// 诊断快照(AI 分析用): 问题卡片全文 + 原始日志尾(最多 tailChars 字符)。
    QString snapshotText(int tailChars = 4000) const;

signals:
    /// 由 Log 观察者回调（非 GUI 线程）emit；level 为 int(fira::LogLevel)。
    void logArrived(int level, QString tag, QString msg);
    /// ERROR 数量变化时发出，供 MainWindow 给"诊断"标签着色（0=正常）。
    void errorCountChanged(int errorCount);

private slots:
    void onLog(int level, QString tag, QString msg);
    void onClear();

private:
    const Rule* match(int level, const QString& tag, const QString& msg) const;
    void updateStatus();

    QListWidget* cards_   = nullptr;   // 上半区：问题卡片
    QTextEdit*   rawLog_  = nullptr;   // 下半区：原始 WARN/ERROR 尾
    QLabel*      status_  = nullptr;
    QPushButton* btnClear_ = nullptr;

    QString lastCardKey_;              // 去重：上一张卡片的 title
    int     lastCardCount_ = 0;
    QListWidgetItem* lastCardItem_ = nullptr;
    int     errorCount_ = 0;
};

} // namespace fira::ui
