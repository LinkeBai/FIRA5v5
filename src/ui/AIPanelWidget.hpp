#pragma once
/// @file AIPanelWidget.hpp
/// @brief AI 聊天面板 — 与 Claude Code 交互的内嵌对话界面
/// @date 2026-07-08

#include <QWidget>
#include <QTextEdit>
#include <QLineEdit>
#include <QPushButton>
#include <QLabel>

namespace fira::ui {

class AIPanelWidget : public QWidget {
    Q_OBJECT

public:
    explicit AIPanelWidget(QWidget* parent = nullptr);

    /// Add an AI message to the chat.
    void addAIMessage(const QString& text);

    /// Add a user message to the chat.
    void addUserMessage(const QString& text);

    /// Set whether the AI is currently processing.
    void setProcessing(bool processing);

signals:
    /// Emitted when the user sends a message.
    void messageSent(const QString& message);

private slots:
    void onSendClicked();

private:
    QTextEdit*   chatHistory_ = nullptr;
    QLineEdit*   inputField_  = nullptr;
    QPushButton* sendButton_  = nullptr;
    QLabel*      statusLabel_ = nullptr;
};

} // namespace fira::ui
