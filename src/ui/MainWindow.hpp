#pragma once
#include "std13/GoalLineRecorder.hpp"
/// @file MainWindow.hpp
/// @brief Qt6 主窗口 — 还原原版 MFC 界面布局
/// @date 2026-07-06
///
/// 原版布局 (FIRADlg, 705x400):
///   左侧: 视频画面 + 相机控制按钮 + 参数设置
///   右侧: 属性页 (4个标签页)

#include <QMainWindow>
#include <QTabWidget>
#include <future>
#include <thread>
#include <mutex>
#include <atomic>
#include <QLabel>
#include <QPushButton>
#include <QComboBox>
#include <QLineEdit>
#include <QCheckBox>
#include <QRadioButton>
#include <QTimer>
#include <QStringList>
#include <array>
#include <chrono>
#include <memory>

#include "core/Types.hpp"
#include "vision/VisionEngine.hpp"
#include "strategy/StrategyEngine.hpp"
#include "hal/Interfaces.hpp"
#include "ai/DataRecorder.hpp"
#include "std13/Std13Runner.hpp"

class QNetworkAccessManager;
class QProcess;
class QResizeEvent;
class QFile;

namespace fira::ui {

class CameraCalibWidget;
class ColorTunerWidget;
class FieldViewWidget;
class GameControlWidget;
class Std13Widget;
class TuningTrialsWidget;
class DiagnosticsPanel;
class AIPanelWidget;

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    void initialize(std::unique_ptr<hal::ICamera> camera,
                    std::unique_ptr<hal::ITransmitter> transmitter);

signals:
    void frameProcessed(const VisionResult& result);

private slots:
    void onOpenDevice();
    void onCloseDevice();
    void onStartGrab();
    void onStopGrab();
    void onSoftTrigger();
    void onGrabTick();
    void onStartGame();
    void onStopGame();
    void onResetGame();

private:
    void setupUI();
    void runPipeline(const cv::Mat& frame);
    /// 视觉流水线化(2026-07-27 提帧率): runPipeline 只做 拜耳/存帧/显示 并把
    /// process() 抛到工作线程; 完成后 onGrabTick 收割并调 finishVision(策略/发车/
    /// 遥测/PNG)。帧N处理与帧N+1采集显示重叠, 环率= max(视觉, UI) 而非总和。
    void finishVision(const VisionResult& vision, const cv::Mat& bgr);
    std::future<VisionResult> visFut_;   // 在途视觉任务(无效=空闲)
    bool     visBusy_ = false;
    // 预取槽(2026-07-27 真流水线): 视觉算帧N的同时 UI 抓取+预处理帧N+1 存此,
    // N一收割立刻提交N+1=无缝衔接。此前视觉在算时UI干等→环时=grab+prep+vision串行和。
    bool     preFetched_ = false;
    cv::Mat  preRaw_, preBgr_;
    void submitVision(const cv::Mat& raw, const cv::Mat& bgr, qint64 captureMs);   // 抛视觉到工作线程
    qint64 preCaptureMs_ = 0;
    QString auditDir_;
    QFile* auditFile_ = nullptr;
    long long auditFrame_ = 0;
    std13::GoalLineRecorder goalLineRecorder_;
    bool goalRecordRight_=false;
    long long goalRecordStartMs_=0;
    TuningTrialsWidget* tuningTrials_=nullptr;
    std::future<bool> auditImageFuture_;
    void writeVisionAudit(const VisionResult& vision, const cv::Mat& bgr);
    void closeVisionAudit();

    // ── 发送线程(2026-07-27 "一动掉30fps"实锤: USB340 HID 链路一次 send 阻塞 ~20ms,
    // 131Hz 每帧发=环时被发车主宰)。UI 只投递"最新指令", 本线程按链路自然节奏发送
    // (阻塞发生在这里, 环路零阻塞); 中间帧天然合并=车恒拿最新指令。──
    std::thread       sendThread_;
    std::atomic<bool> sendRun_{false};
    std::mutex        sendMx_;
    WheelVelocity     sendBuf_[5];
    bool              sendPending_ = false;
    int               stopBursts_  = 0;      // >0: 发N次急停(优先于普通指令)
    std::atomic<double> perfSendMs_{0.0};    // 单次send耗时EMA(验证HID阻塞假设)
    void senderLoop();
    void postSend(const WheelVelocity c5[5]);
    void postStop(int bursts = 1);
    bool     fastLoop_ = false;          // vision_tune.ini fastLoop=1 开高速环(默认关=稳态40ms)
    bool     quietVision_ = false;       // vision_tune.ini quietVision=1 常静默视觉诊断I/O
    bool     post1442Vision_ = false;
    bool     debugGameLogCfg_ = true;    // vision_tune.ini debugGameLog=0 关比赛调试日志盘写
    int      strategyHz_ = 25;           // vision_tune.ini strategyHz: 策略/发车节拍(25=验证基线)
    cv::Mat  visBgr_;                    // 在途帧的BGR(finishVision 用)
    double   perfBayerMs_ = 0, perfShowMs_ = 0, perfVisMs_ = 0;   // 分段耗时(跨拍传递)
    double   perfStratMs_ = 0, perfCtrlMs_ = 0;   // 策略step/控制段耗时(查比赛掉帧)
    bool checkReady();
    void syncGameConfig();   // 把"比赛"页选择同步进策略引擎 config_
    void startAutoCalib();          // 一键自动标定: 确认空场→武装抓帧状态机
    void launchAutoCalibScript();   // 两帧齐 → QProcess 跑 auto_calib.py
    void calibrateParallax();       // 视差一键校准: 已知点车反解相机高度
    VisionResult lastVision_;       // 最近一帧视觉结果(视差校准取车位用)
    void resizeEvent(QResizeEvent* e) override;
    void applyUiScale();            // 窗口尺寸→缩放因子: 字体+固定尺寸控件等比放大
    double lastUiScale_ = 0.0;      // 上次已应用因子(0=未应用, 首次必生效)

    // Hardware
    std::unique_ptr<hal::ICamera> camera_;
    std::unique_ptr<hal::ITransmitter> transmitter_;

    // Engines
    VisionEngine visionEngine_;
    fira::strategy::StrategyEngine strategyEngine_;
    // 13取7 标准动作: 勾选"13取7"页的启用后, 开始比赛走它而不是 5v5 策略
    fira::std13::Runner std13Runner_;
    bool std13Active_ = false;
    // 控制环秒表(2026-07-17): 采集/环周期耗时, runPipeline 汇总打点
    double perfGrabMs_ = 0.0;
    double perfLoopMs_ = 0.0;
    fira::ai::DataRecorder dataRecorder_;   // 「比赛数据输出」→ match_record.jsonl

    // == Camera control ==
    QPushButton* btnOpen_   = nullptr;
    QPushButton* btnClose_  = nullptr;
    QPushButton* btnStart_  = nullptr;
    QPushButton* btnStop_   = nullptr;
    QPushButton* btnSoft_   = nullptr;
    QComboBox*   cmbTrigger_= nullptr;

    // == Parameters ==
    QLineEdit*   editShutter_ = nullptr;
    QLineEdit*   editGain_    = nullptr;
    QComboBox*   cmbAwb_      = nullptr;   // 自动白平衡 关/开
    QLineEdit*   editWbRatio_ = nullptr;   // 白平衡系数（自动关时手动设）
    QComboBox*   cmbBayer_    = nullptr;   // Bayer 解码排列（现场调试用）
    QCheckBox*   chkImprove_  = nullptr;
    // 进化参数/自适应世界模型开关已移到「比赛」页「策略选择」板块(GameControlWidget)
    QCheckBox*   chkSaveBmp_  = nullptr;
    QRadioButton* radioTeamYellow_ = nullptr;  // 队色→发射频率: 黄=402MHz
    QRadioButton* radioTeamBlue_   = nullptr;  //               蓝=418MHz

    // == Init / Data ==
    QPushButton* btnRgbH_   = nullptr;
    QPushButton* btnSave_   = nullptr;
    QPushButton* btnSaveAs_ = nullptr;
    QPushButton* btnLoad_   = nullptr;
    QLineEdit*   editCapRate_  = nullptr;
    QLineEdit*   editProcRate_ = nullptr;
    QLineEdit*   editLostFrame_= nullptr;
    QCheckBox*   chkDataPrep_  = nullptr;
    QCheckBox*   chkDataGame_  = nullptr;

    // == Property Sheet ==
    QTabWidget* tabWidget_ = nullptr;
    CameraCalibWidget* calibWidget_ = nullptr;   // 标定页(一键标定进度回显用)
    ColorTunerWidget* colorTuner_ = nullptr;
    FieldViewWidget* fieldView_ = nullptr;
    GameControlWidget* gameControl_ = nullptr;
    Std13Widget* std13Panel_ = nullptr;
    DiagnosticsPanel* diagPanel_ = nullptr;
    AIPanelWidget* aiPanel_ = nullptr;               // AI 分析页(大模型)
    QNetworkAccessManager* aiNet_ = nullptr;          // AI HTTP 客户端
    void sendAIRequest(const QString& userQuestion);  // 组上下文→POST→回显

    // == Status ==
    QLabel* fpsLabel_   = nullptr;
    QLabel* freqLabel_  = nullptr;
    QLabel* stateLabel_ = nullptr;
    // 标定来源常驻指示(2026-07-20): 启动 LOGI 会被诊断页 200 行滚动日志冲掉,
    // 现场操作员必须能随时看到在用哪套标定(自动bin/手动yml/无)。
    QLabel* calibLabel_ = nullptr;

    // == Timer ==
    QTimer* grabTimer_ = nullptr;

    // State
    bool isRunning_   = false;
    std::vector<cv::Point2f> calibSig_;  // 标定签名点(白线应在的像素)
    QVector<QPointF> fieldBoundaryRaw_;  // 场界原始像素多边形(标定系, 供回正重投)
    QVector<QPolygonF> boxPolysRaw_;     // 左大禁区/门区轮廓像素(标定表反解, 供回正重投)
    double lastAlignDx_ = 0, lastAlignDy_ = 0, lastAlignDeg_ = 0;  // 上次已投的回正参数
    long sigCheckCtr_  = 0;              // 签名对照分频计数
    int  sigLowStreak_ = 0;              // 连续低命中次数(3次才报, 防单帧遮挡误报)
    bool sigAlarmed_   = false;          // 已报警(去重)
    bool isHoming_    = false;   // "归位"控制环激活中（与 isRunning_ 互斥）
    int  diagFrame_   = 0;       // 诊断帧录制计数(比赛/归位期间每帧++, 每30帧存一张俯视图)
    QFile* telemFile_ = nullptr;  // debug_frames/telemetry.jsonl 追加句柄(A逐帧遥测, 懒开)
    /// 每帧写一行 JSON 遥测(纯观测: 只读引擎/vision/cmds, 不改任何决策/轮速)。仅 isRunning_ 时调。
    void writeTelemetry(const VisionResult& vision,
                        const std::array<WheelVelocity, 12>& cmds);
    bool deviceOpened_ = false;
    GameConfig gameConfig_;

    // 采色成功自动保存：阈值变动时"武装"，识别到 5 车时落盘一次即"解除"，
    // 避免识别稳定在 5 车后每帧重复写盘。见 runPipeline()。
    bool autoSaveArmed_ = false;

    // Bayer 解码排列运行时覆盖：0=用相机检测值，非 0=界面手选的 cv 转换码。
    // 实际默认在 setupUI() 里把下拉框设成 BG（本机大恒实测 BGGR）时同步写入，
    // 不在此引用 cv 枚举以免把 imgproc 头传染给所有 include 本文件的单元。
    int bayerOverride_ = 0;

    // 帧数显示（对应老版本 m_CaptureRate/m_ProcessRate/m_LostFrame）：
    // 采集/处理按 1 秒窗口算速率，丢帧是累计计数，见 runPipeline()/onGrabTick()。
    int captureCount_ = 0;
    int processCount_ = 0;
    int lostFrameCount_ = 0;
    std::chrono::steady_clock::time_point rateWindowStart_;

    // ── 保险·相机断线自动重连(2026-07-19 实锤: status=-14 连续28017次取图失败
    // 无自愈, 车执行最后一条轮速指令跑瞎, 只能人工重启整个App) ──
    // 断流0.5s(12帧)→全车急停一次; 2s(50帧)→close+open 自动重连; 失败每5s重试。
    bool saveFrameRequested_ = false;   // 存当前帧(标定样本): 按钮置位, 管线消费

    // ── 一键自动标定状态机(2026-07-20, 单帧提速版): 0=闲 1=待抓帧
    //    2=待空场哨兵放行(同帧视觉结果) 4=脚本运行中。抓帧在 runPipeline
    //    消费, 哨兵放行即起脚本(--fast, 约5秒), 脚本完 → 热加载。──
    int  autoCalibState_ = 0;

    // 逐车轮速微调(2026-07-21: 3号车起步右拐一类的电机/摩擦不对称)。
    // exe目录 wheel_trim.ini: trimL3=0.93 之类, 缺省全 1.0。发射前逐车乘系数。
    double trimL_[5] = {1, 1, 1, 1, 1};
    double trimR_[5] = {1, 1, 1, 1, 1};
    void loadWheelTrim();
    void loadCalibSignature();               // 标定失配自检: 白线签名点加载
    void checkCalibSignature(const cv::Mat& bgr);  // 每100帧对照命中率, 失配报警
    void updateBoundaryOverlay();            // 蓝框按当前回正修正重投(立即生效)
    void applyWheelTrim(WheelVelocity c5[5]) const;
    QStringList autoCalibFrames_;           // 已抓帧绝对路径(送脚本)
    QString autoCalibOut_;                  // 脚本 stdout 累积(实时进度+终报)
    QProcess* autoCalibProc_ = nullptr;     // 运行中的 auto_calib.py(闲=null)
    int  grabFailStreak_  = 0;      // 连续取图失败帧计数(成功即清零)
    int  reopenCooldown_  = 0;      // 重连尝试倒计时(tick数)
    bool camReconnecting_ = false;  // 已进入重连状态机(相机已close, 等待重开)
    bool blindStopSent_   = false;  // 断流急停已发(每次断流事件只发一次)
};

} // namespace fira::ui
