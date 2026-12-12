/// @file repro_old.cpp
/// @brief 同一现场盘面喂旧版(陈旭东)参照 —— 定性: 役2背球是移植分歧还是旧版固有。
/// 编译见 run.sh(带 oldsrc, 同 match_sim 配方)。
#include "oldref_frame.hpp"
#include <cstdio>

int main() {
    oldframe::init();
    oldframe::reset();
    double our[5][3] = {
        {13.7, 78.0, -2.18166},   // -125°
        {20.5, 92.3, -1.65806},   // -95°
        {61.2, 45.7,  2.39110},   // 137°
        {20.4, 84.5,  1.48353},   // 85°
        {3.5,  89.8, -1.62316},   // -93°
    };
    double opp[5][2] = {{160,40},{160,90},{180,120},{200,60},{214,90}};
    double ball[2] = {134.5, 58.4};

    std::printf("旧版参照(IsStart=1 开球窗40帧后进常规):\n");
    for (int f = 1; f <= 160; ++f) {
        oldframe::runFrame(our, opp, ball);
        if (f % 15 != 0 || f <= 40) continue;
        std::printf("F%-3d 役:", f);
        for (int c = 1; c <= 5; ++c) std::printf("%d ", oldframe::roleOfCar(c));
        std::printf(" 轮速:");
        for (int c = 1; c <= 5; ++c) {
            auto w = oldframe::wheel(c);
            std::printf(" c%d(%.1f,%.1f)", c, w.left, w.right);
        }
        std::printf("\n");
    }
    return 0;
}
