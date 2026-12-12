/// @file vis_bench.cpp
/// @brief 视觉管线离线基准(2026-07-27 提帧率): 真实帧×N次跑 VisionEngine::process,
///        配合 FIRA_VISPERF=1 的分段秒表精确定位 33ms 热点。不碰相机/策略/金标。
/// 用法: vis_bench <frame.png> <colors.yml> <groundmap.bin> [N=200] [denoise=3]

#include "vision/VisionEngine.hpp"
#include "vision/Calibration.hpp"
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstdio>
#include <cstdlib>

using namespace fira;

int main(int argc, char** argv) {
    if (argc < 4) {
        std::printf("vis_bench <frame.png> <colors.yml> <groundmap.bin> [N=200] [denoise=3]\n");
        return 1;
    }
#ifdef _WIN32
    _putenv("FIRA_VISPERF=1");           // 开分段秒表(process 内静态首查)
#else
    setenv("FIRA_VISPERF", "1", 1);
#endif
    const int N       = (argc > 4) ? std::atoi(argv[4]) : 200;
    const int denoise = (argc > 5) ? std::atoi(argv[5]) : 3;
    const int sparse  = (argc > 6) ? std::atoi(argv[6]) : 1;   // 0=强制密集(A/B对比)

    cv::Mat frame = cv::imread(argv[1], cv::IMREAD_COLOR);
    if (frame.empty()) { std::printf("BAD_FRAME %s\n", argv[1]); return 1; }
    std::printf("帧: %dx%d  N=%d  denoise=%d  OpenCV线程=%d\n",
                frame.cols, frame.rows, N, denoise, cv::getNumThreads());

    // colors.yml: hsi_thresholds 8x6 (h_min h_max s_min s_max i_min i_max)
    ColorThresholdTable table{};
    {
        cv::FileStorage fs(argv[2], cv::FileStorage::READ);
        if (!fs.isOpened()) { std::printf("BAD_COLORS %s\n", argv[2]); return 1; }
        cv::Mat m; fs["hsi_thresholds"] >> m;
        if (m.rows < (int)kNumObjectTypes || m.cols < 6) {
            std::printf("BAD_THRESH rows=%d cols=%d\n", m.rows, m.cols); return 1; }
        int active = 0;
        for (int o = 0; o < (int)kNumObjectTypes; ++o) {
            table[o].h_min = m.at<int>(o, 0); table[o].h_max = m.at<int>(o, 1);
            table[o].s_min = m.at<int>(o, 2); table[o].s_max = m.at<int>(o, 3);
            table[o].i_min = m.at<int>(o, 4); table[o].i_max = m.at<int>(o, 5);
            bool matchAll = table[o].h_min <= 0 && table[o].h_max >= 3600 &&
                            table[o].s_min <= 0 && table[o].s_max >= 100 &&
                            table[o].i_min <= 0 && table[o].i_max >= 255;
            if (!matchAll) ++active;
        }
        std::printf("阈值: %d 个对象启用\n", active);
    }

    VisionEngine::Config cfg;
    cfg.denoiseKernel = denoise;
    cfg.sparseFast = sparse != 0;
    cfg.groundMap = Calibration::loadGroundMapBin(argv[3], cv::Size(frame.cols, frame.rows));
    std::printf("groundMap: %s\n", cfg.groundMap.empty() ? "空(无ROI, 全幅)" : "已载(ROI生效)");

    VisionEngine eng;
    eng.initialize(cfg);
    eng.setThresholds(table);

    // 预热3帧(LUT载入/首帧分配)
    for (int i = 0; i < 3; ++i) eng.process(cv::Mat(), frame);

    auto t0 = std::chrono::steady_clock::now();
    int vis = 0, opp = 0;
    for (int i = 0; i < N; ++i) {
        VisionResult r = eng.process(cv::Mat(), frame);
        vis += r.numOurRobots;
        opp += r.numOpponents;
    }
    auto t1 = std::chrono::steady_clock::now();
    double totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::printf("════ 总均: %.2f ms/帧 (≈%.1f fps 视觉侧)  检出车均=%.1f 对手均=%.1f ════\n",
                totalMs / N, 1000.0 / (totalMs / N), (double)vis / N, (double)opp / N);
    {   // 位置(世界系)——双路(稀疏/密集)对比一致性用
        VisionResult r = eng.process(cv::Mat(), frame);
        for (int i = 0; i < r.numOurRobots; ++i)
            std::printf("  我方[%d] id=%d 世界(%.1f,%.1f) 朝向%.1f°\n", i, r.robotIDs[i],
                        r.ourRobots[i].x, r.ourRobots[i].y, r.ourRobots[i].theta * 57.2958);
        for (int i = 0; i < r.numOpponents; ++i)
            std::printf("  对手[%d] 世界(%.1f,%.1f)\n", i, r.opponents[i].x, r.opponents[i].y);
        std::printf("  球: %s (%.1f,%.1f)\n", r.ballVisible ? "可见" : "无",
                    r.ball.x, r.ball.y);
    }
    std::printf("(分段均值见上方 VISPERF 日志行, 每100帧一行)\n");
    return 0;
}
