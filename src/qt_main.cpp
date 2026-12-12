/// @file qt_main.cpp
/// @brief Qt6 GUI 版本入口 — 使用完整的 Qt 窗口界面
/// @date 2026-07-06 创建 / 2026-07-08 接入真实硬件驱动
///
/// 硬件选择（按编译配置与命令行参数）：
///   相机：  默认大恒相机（ENABLE_HAL_WIN 且装有 Galaxy SDK 时编译进来），
///           `--sim [源]` 强制用模拟相机（源=视频文件路径或摄像头序号，默认"0"）
///   发射器：默认 USB340 32位桥接（usb340_bridge.exe + USB340HID61.dll
///           放 exe 同目录，见 src/hal/win/bridge/），`--simtx` 强制模拟发射器
///
/// 运行时依赖（真实相机模式）：GxIAPI.dll 需在 PATH 或 exe 同目录
/// （默认位于 D:\GalaxySDK\APIDll\Win64）。
///
/// 注：调试时 VS 输出窗口的 "Microsoft C++ 异常: CacheOverflowException"
/// 来自 Windows 系统的 DWrite.dll（DirectWrite 字体引擎）内部，自抛自接，
/// 不会传入本程序，无害。不要试图在应用层"修复"它。

#include <QApplication>
#include <QStringList>
#include "core/Log.hpp"
#include "strategy/RoleExecutor.hpp"
#include "ui/MainWindow.hpp"
#include "ui/Std13Widget.hpp"
#include "ui/TuningTrialsWidget.hpp"
#include <QTemporaryDir>
#include <QTableWidget>
#include <QSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QFile>
#include <QJsonDocument>
#include <QPixmap>
#include "hal/sim/SimCamera.hpp"
#include "hal/sim/SimTransmitter.hpp"
#ifdef FIRA_HAS_DAHENG
#include "hal/win/DahengCamera.hpp"
#endif
#ifdef FIRA_HAS_HAL_WIN
#include "hal/win/USB340BridgeTransmitter.hpp"
#endif

// 角色日志适配器：把 33 个 ROLE_LOG 埋点接到统一日志。加节流——每车只在
// (role,func) 变化时打印，避免每帧刷屏。car 取值 1-5。
static void roleLogAdapter(int car, int role, const char* fn) {
    static int  lastRole[6] = {-1, -1, -1, -1, -1, -1};
    static const char* lastFn[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    if (car < 1 || car > 5) return;
    if (lastRole[car] == role && lastFn[car] == fn) return;
    lastRole[car] = role;
    lastFn[car]   = fn;
    LOGD("STRATEGY", "car%d role=%d fn=%s", car, role, fn ? fn : "-");
}

int main(int argc, char* argv[]) {
    fira::Log::init();
    fira::strategy::setRoleLogger(&roleLogAdapter);

    QApplication app(argc, argv);
    app.setApplicationName("FIRA 5V5");
    app.setStyle("Fusion");

    QStringList args = app.arguments();
    const int preview=args.indexOf("--preview-std13");
    if(preview>=0 && preview+1<args.size()) {
        fira::ui::Std13Widget panel;panel.resize(720,1250);panel.ensurePolished();
        app.processEvents();
        return panel.grab().save(args[preview+1]) ? 0 : 1;
    }
    bool forceSimCam = args.contains("--sim");
    bool forceSimTx  = args.contains("--simtx");

    fira::ui::MainWindow window;

    // ── 相机：优先大恒，--sim 或未编译硬件驱动时回落模拟 ──
    std::unique_ptr<fira::hal::ICamera> camera;
#ifdef FIRA_HAS_DAHENG
    if (!forceSimCam) {
        camera = std::make_unique<fira::hal::DahengCamera>();
    }
#endif
    if (!camera) {
        // 模拟相机源：--sim 后跟的参数（视频文件或摄像头序号），默认 "0"
        std::string src = "0";
        int i = args.indexOf("--sim");
        if (i >= 0 && i + 1 < args.size() && !args[i + 1].startsWith("--"))
            src = args[i + 1].toStdString();
        camera = std::make_unique<fira::hal::SimCamera>(src);
    }

    // ── 发射器：优先 32 位桥接（真实 USB340），失败/--simtx 回落模拟 ──
    std::unique_ptr<fira::hal::ITransmitter> transmitter;
#ifdef FIRA_HAS_HAL_WIN
    if (!forceSimTx) {
        transmitter = std::make_unique<fira::hal::USB340BridgeTransmitter>(402);  // 402=黄队
    }
#endif
    if (!transmitter) {
        transmitter = std::make_unique<fira::hal::SimTransmitter>();
    }

    window.initialize(std::move(camera), std::move(transmitter));
    window.show();

    return app.exec();
}
