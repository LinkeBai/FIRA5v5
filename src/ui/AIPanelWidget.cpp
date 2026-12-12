/// @file AIPanelWidget.cpp
/// @brief AI 聊天面板 — 与 Claude Code 交互的内嵌聊天界面
/// @date 2026-07-08
///
/// 提供实时战术建议、策略参数调优和代码生成的对话接口。
/// 纯 UI 层，消息处理交由上层（MainWindow）桥接到 ai 模块。

#include "AIPanelWidget.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QDateTime>

namespace fira::ui {

// ═══════════════════════════════════════════════════════════════
//  构造与 UI 布局
// ═══════════════════════════════════════════════════════════════

AIPanelWidget::AIPanelWidget(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);

    // Status
    statusLabel_ = new QLabel("AI: Ready");
    statusLabel_->setStyleSheet("color: gray; font-style: italic;");
    layout->addWidget(statusLabel_);

    // Chat history
    chatHistory_ = new QTextEdit;
    chatHistory_->setReadOnly(true);
    chatHistory_->setMinimumHeight(100);
    chatHistory_->setPlaceholderText("Ask Claude about strategy, parameters, or gameplay...");
    layout->addWidget(chatHistory_);

    // Input area
    auto* inputLayout = new QHBoxLayout;
    inputField_ = new QLineEdit;
    inputField_->setPlaceholderText("e.g., 'Suggest a better formation for zone 9'");
    inputLayout->addWidget(inputField_);

    sendButton_ = new QPushButton("Send");
    sendButton_->setDefault(true);
    inputLayout->addWidget(sendButton_);
    layout->addLayout(inputLayout);

    // Connect
    connect(sendButton_, &QPushButton::clicked, this, &AIPanelWidget::onSendClicked);
    connect(inputField_, &QLineEdit::returnPressed, this, &AIPanelWidget::onSendClicked);
}

// ═══════════════════════════════════════════════════════════════
//  消息处理
// ═══════════════════════════════════════════════════════════════

void AIPanelWidget::onSendClicked() {
    QString msg = inputField_->text().trimmed();
    if (msg.isEmpty()) return;

    addUserMessage(msg);
    inputField_->clear();
    setProcessing(true);

    emit messageSent(msg);
}

void AIPanelWidget::addAIMessage(const QString& text) {
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
    chatHistory_->append(
        QString("<b style='color:#4CAF50'>Claude [%1]:</b> %2").arg(timestamp, text));
}

void AIPanelWidget::addUserMessage(const QString& text) {
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
    chatHistory_->append(
        QString("<b style='color:#2196F3'>You [%1]:</b> %2").arg(timestamp, text));
}

void AIPanelWidget::setProcessing(bool processing) {
    statusLabel_->setText(processing ? "AI: Thinking..." : "AI: Ready");
    statusLabel_->setStyleSheet(processing
        ? "color: orange; font-weight: bold;"
        : "color: gray; font-style: italic;");
    sendButton_->setEnabled(!processing);
}

} // namespace fira::ui
