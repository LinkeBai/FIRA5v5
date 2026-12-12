/// @file main.cpp
/// @brief FIRA 5V5 Robot Soccer — 跨平台 C++ 主程序
/// @date 2026-07-06
///
/// 用法:
///   FIRA5V5                          → 使用默认摄像头 (index 0)
///   FIRA5V5 --camera 1               → 使用摄像头 1
///   FIRA5V5 --camera video.mp4       → 从视频文件读取
///   FIRA5V5 --headless               → 无窗口模式（仅记录指令）
///
/// 键盘控制:
///   Space → 开始/停止比赛
///   R     → 重置
///   Q/Esc → 退出

#include <iostream>
#include <string>
#include <chrono>
#include <thread>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <thread>

#include "core/Types.hpp"
#include "core/Log.hpp"
#include "vision/VisionEngine.hpp"
#include "strategy/StrategyEngine.hpp"
#include "strategy/MotionControl.hpp"
#include "strategy/RoleExecutor.hpp"
#include "hal/sim/SimCamera.hpp"
#include "hal/sim/SimTransmitter.hpp"

using namespace fira;

// ── 命令行参数解析 ──────────────────────────────────────
struct AppConfig {
    std::string cameraSource = "0";  // 摄像头来源
    bool headless   = false;         // 无窗口模式
    bool showVision = true;          // 显示视觉叠加
    int  frameSkip  = 0;            // 跳帧（0=不跳，1=每隔一帧）
};

AppConfig parseArgs(int argc, char* argv[]) {
    AppConfig cfg;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--camera" && i + 1 < argc) cfg.cameraSource = argv[++i];
        else if (arg == "--headless")          cfg.headless = true;
        else if (arg == "--no-vision")         cfg.showVision = false;
        else if (arg == "--skip" && i + 1 < argc) cfg.frameSkip = std::stoi(argv[++i]);
        else if (arg == "--help") {
            std::cout << "FIRA 5V5 v2.0\n"
                      << "  --camera <n|file>  摄像头来源 (default: 0)\n"
                      << "  --headless         无窗口模式\n"
                      << "  --no-vision        不显示视觉叠加\n"
                      << "  --skip <n>         跳帧数\n";
            exit(0);
        }
    }
    return cfg;
}

// ── 视觉叠加绘制 ────────────────────────────────────────
void drawOverlay(cv::Mat& frame, const VisionResult& vision,
                 const fira::strategy::StrategyEngine& engine) {
    auto drawCross = [&](Vec2 pos, cv::Scalar color, int size, const char* label) {
        cv::Point pt(static_cast<int>(pos.x / 220.0 * frame.cols),
                     static_cast<int>((180.0 - pos.y) / 180.0 * frame.rows));
        cv::line(frame, {pt.x - size, pt.y}, {pt.x + size, pt.y}, color, 2);
        cv::line(frame, {pt.x, pt.y - size}, {pt.x, pt.y + size}, color, 2);
        if (label) cv::putText(frame, label, {pt.x + size + 2, pt.y},
                                cv::FONT_HERSHEY_SIMPLEX, 0.4, color, 1);
    };

    // 绘制对手（蓝色）
    for (int i = 0; i < vision.numOpponents; ++i)
        drawCross(vision.opponents[i], cv::Scalar(255, 0, 0), 6, nullptr);

    // 绘制我方机器人（黄色）
    for (int i = 0; i < vision.numOurRobots; ++i) {
        cv::Scalar color(0, 255, 255);
        drawCross(vision.ourRobots[i].position(), color, 8,
                  ("R" + std::to_string(vision.robotIDs[i] + 1)).c_str());
        // 方向线
        auto& r = vision.ourRobots[i];
        cv::Point pt1(static_cast<int>(r.x / 220.0 * frame.cols),
                      static_cast<int>((180.0 - r.y) / 180.0 * frame.rows));
        cv::Point pt2(static_cast<int>(pt1.x + 12 * std::cos(r.theta)),
                      static_cast<int>(pt1.y - 12 * std::sin(r.theta)));
        cv::arrowedLine(frame, pt1, pt2, color, 2);
    }

    // 绘制球（橙色）
    drawCross(vision.ball,
              vision.ballVisible ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 80, 150),
              5, nullptr);

    // 状态信息
    int zone = engine.currentZone();
    int form = engine.currentFormation();
    cv::putText(frame,
                "Zone: " + std::string(strategy::zoneName(zone)) +
                " | Form: " + std::to_string(form),
                {10, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
}

// 角色日志适配器（节流：每车仅在 role/func 变化时打印），见 qt_main.cpp 同名函数。
static void roleLogAdapter(int car, int role, const char* fn) {
    static int  lastRole[6] = {-1, -1, -1, -1, -1, -1};
    static const char* lastFn[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    if (car < 1 || car > 5) return;
    if (lastRole[car] == role && lastFn[car] == fn) return;
    lastRole[car] = role;
    lastFn[car]   = fn;
    LOGD("STRATEGY", "car%d role=%d fn=%s", car, role, fn ? fn : "-");
}

// ═══════════════════════════════════════════════════════════════
int main(int argc, char* argv[]) {
    fira::Log::init();
    fira::strategy::setRoleLogger(&roleLogAdapter);
    std::cout << "FIRA 5V5 Robot Soccer v2.0" << std::endl;
    std::cout << "Press SPACE to start/stop, Q to quit" << std::endl;

    auto cfg = parseArgs(argc, argv);

    // ── 初始化摄像头 ──────────────────────────────────
    hal::SimCamera camera(cfg.cameraSource);
    if (!camera.open()) {
        std::cerr << "Failed to open camera: " << cfg.cameraSource << std::endl;
        return 1;
    }
    auto info = camera.getInfo();
    std::cout << "Camera: " << info.width << "x" << info.height
              << " @ " << info.fps << "fps" << std::endl;

    // ── 初始化发射器（记录指令到文件）─────────────────
    hal::SimTransmitter transmitter("wheel_commands.log");
    transmitter.init();
    transmitter.setFrequency(418);

    // ── 初始化视觉引擎 ────────────────────────────────
    VisionEngine visionEngine;
    VisionEngine::Config vcfg;
    vcfg.teamBlobMinArea = 50;   // 适应近距离摄像头
    vcfg.teamBlobMaxArea = 5000;
    vcfg.oppBlobMinArea  = 30;
    vcfg.oppBlobMaxArea  = 5000;
    vcfg.ballBlobMinArea = 20;
    vcfg.ballBlobMaxArea = 5000;
    visionEngine.initialize(vcfg);

    // 设置默认颜色阈值（黄色队、蓝色对手、橙色球）
    ColorThresholdTable thresholds;
    thresholds[static_cast<int>(ObjectType::TEAM)]  = {500, 1300, 30, 100, 30, 255};
    thresholds[static_cast<int>(ObjectType::OPP)]   = {2200, 2600, 30, 100, 20, 255};
    thresholds[static_cast<int>(ObjectType::BALL)]  = {100, 500, 40, 100, 40, 255};
    thresholds[static_cast<int>(ObjectType::MEMB1)] = {3200, 3400, 30, 100, 30, 255};
    thresholds[static_cast<int>(ObjectType::MEMB2)] = {1800, 2100, 30, 100, 30, 255};
    visionEngine.setThresholds(thresholds);

    // ── 初始化策略引擎 ────────────────────────────────
    strategy::StrategyEngine strategyEngine;
    GameConfig gameCfg;
    gameCfg.mode      = GameMode::MiroSot;
    gameCfg.fieldHalf = FieldHalf::Left;
    gameCfg.startMode = StartMode::NormalStart;
    strategyEngine.initialize(gameCfg);

    // ── 状态变量 ──────────────────────────────────────
    bool running    = false;
    int  frameCount = 0;
    auto lastTime   = std::chrono::steady_clock::now();
    double fps      = 0.0;
    std::string windowName = "FIRA 5V5 - Press SPACE to Start";

    // ── 主循环 ────────────────────────────────────────
    cv::Mat rawFrame, displayFrame;
    std::array<WheelVelocity, 12> commands{};

    while (true) {
        // 抓取帧
        if (!camera.grab(rawFrame)) {
            // 摄像头暂时不可用，等待重试，不退出
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        // 跳帧
        if (cfg.frameSkip > 0 && frameCount % (cfg.frameSkip + 1) != 0) {
            frameCount++;
            continue;
        }

        // ── 视觉处理 ──────────────────────────────────
        VisionResult vision = visionEngine.process(rawFrame);

        // ── 策略决策（仅在比赛运行时）─────────────────
        if (running) {
            strategyEngine.step(vision, commands);
            // 发送轮速指令
            WheelVelocity cmds5[5];
            for (int i = 0; i < 5; ++i) cmds5[i] = commands[i + 1];
            transmitter.send(cmds5);
        }

        // ── 显示 ──────────────────────────────────────
        if (!cfg.headless) {
            if (rawFrame.channels() == 1) {
                cv::cvtColor(rawFrame, displayFrame, cv::COLOR_GRAY2BGR);
            } else {
                displayFrame = rawFrame.clone();
            }
            // 缩放到合适大小
            if (displayFrame.cols > 960) {
                double scale = 960.0 / displayFrame.cols;
                cv::resize(displayFrame, displayFrame, {}, scale, scale);
            }

            if (cfg.showVision) {
                drawOverlay(displayFrame, vision, strategyEngine);
            }

            // FPS 显示
            cv::putText(displayFrame,
                        "FPS: " + std::to_string(static_cast<int>(fps)) +
                        (running ? " [RUNNING]" : " [STOPPED]"),
                        {10, displayFrame.rows - 10},
                        cv::FONT_HERSHEY_SIMPLEX, 0.5,
                        running ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 1);

            cv::imshow(windowName, displayFrame);
        }

        // ── 键盘控制 ──────────────────────────────────
        int key = cv::waitKey(1) & 0xFF;
        if (key == 'q' || key == 27) {  // Q 或 Esc 退出
            break;
        } else if (key == ' ') {  // 空格切换比赛状态
            running = !running;
            if (running) {
                std::cout << ">>> Game STARTED <<<" << std::endl;
                strategyEngine.reset();
                strategyEngine.initialize(gameCfg);
                windowName = "FIRA 5V5 [RUNNING]";
            } else {
                std::cout << ">>> Game STOPPED <<<" << std::endl;
                transmitter.stop();
                windowName = "FIRA 5V5 - Press SPACE to Start";
            }
        } else if (key == 'r') {  // R 重置
            strategyEngine.reset();
            std::cout << ">>> Reset <<<" << std::endl;
        }

        // ── FPS 计算 ──────────────────────────────────
        frameCount++;
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - lastTime).count();
        if (elapsed >= 1000) {
            fps = frameCount * 1000.0 / elapsed;
            frameCount = 0;
            lastTime = now;
        }
    }

    // ── 清理 ──────────────────────────────────────────
    transmitter.stop();
    camera.close();
    cv::destroyAllWindows();
    std::cout << "FIRA 5V5 exited. " << std::endl;
    return 0;
}
