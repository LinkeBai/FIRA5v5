/// @file avoid_diff.cpp
/// @brief 原语级避障差分：新版 Avoidance.cpp 原语 vs 旧版 CDecisionMakingx 避障方法。
///
/// 网格逐点同喂新旧，对比 (L,R) 轮速。输出每原语一致率 + 首个分歧点完整输入/输出。
/// 新旧两套源互不 include 对方头，靠 avoid_oldref.hpp 的纯 double POD 接口桥接。
#include "core/Types.hpp"
#include "strategy/Avoidance.hpp"
#include "avoid_oldref.hpp"

#include <array>
#include <cstdio>
#include <cmath>
#include <string>
#include <vector>

using namespace fira;
using fira::WheelVelocity;

namespace {

constexpr double M_PI_ = 3.14159265358979323846;

bool close(double a, double b) {
    return std::fabs(a - b) <= 1e-4 * (1.0 + std::fabs(a) + std::fabs(b));
}

struct Stat {
    const char* name;
    int total = 0, agree = 0, triggered = 0;
    bool haveFirst = false;
    std::string firstInput;
    double nl = 0, nr = 0, ol = 0, or_ = 0;
};

void record(Stat& s, bool oldTriggered, WheelVelocity nw, avoidold::W ow,
            const std::string& input) {
    s.total++;
    if (oldTriggered) s.triggered++;
    bool ok = close(nw.left, ow.l) && close(nw.right, ow.r);
    if (ok) s.agree++;
    else if (!s.haveFirst) {
        s.haveFirst = true;
        s.firstInput = input;
        s.nl = nw.left; s.nr = nw.right; s.ol = ow.l; s.or_ = ow.r;
    }
}

// —— 网格 ——
const double RX[] = {20, 60, 110, 160, 200};
const double RY[] = {30, 90, 150};
const double RT[] = {0.0, M_PI_ / 2.0, M_PI_};
// directionPt 典型目标
const double DP[][2] = {{200, 90}, {110, 90}, {20, 90}, {110, 150}, {110, 30}, {180, 60}};

// 4 组队友布局：给出 slot1..4 的 4 个"其他队友"位置(被测车放 slot0)。
// 坐标带 .3 小数偏移，避免与整数 robot 网格点重合(旧版按位置跳过重合障碍，
// 与新版按 index 跳过在【坐标完全相同】时语义不同——真实数据无重合，仅测网格伪影)。
// A 无靠近(远离)  B 一队友挡路  C 两队友成簇  D 贴边
const double LAYOUTS[4][4][2] = {
    {{205.3, 175.3}, {205.3, 10.3}, {5.3, 175.3}, {5.3, 10.3}},   // A 四角远离
    {{90.3, 90.3},   {205.3, 10.3}, {5.3, 175.3}, {5.3, 10.3}},   // B 中路一车
    {{88.3, 88.3},   {95.3, 95.3},  {205.3, 10.3}, {5.3, 175.3}}, // C 中路成簇(相距<16)
    {{110.3, 175.3}, {110.3, 8.3},  {8.3, 90.3},  {212.3, 90.3}}, // D 贴四边
};

// 对手布局(用于 opponents/all 原语，numOpp=5)。同带 .3 偏移避开网格点。
const double OPP_LAYOUTS[3][5][2] = {
    {{90.3, 90.3}, {205.3, 10.3}, {5.3, 175.3}, {5.3, 10.3}, {205.3, 175.3}},   // 中路一车
    {{88.3, 88.3}, {95.3, 95.3},  {110.3, 90.3}, {5.3, 10.3}, {205.3, 175.3}},  // 中路三车成簇
    {{60.3, 90.3}, {160.3, 90.3}, {110.3, 40.3}, {110.3, 140.3}, {30.3, 30.3}}, // 散布
};

void makeTeam(int layout, double rx, double ry, double rt, double team[5][3]) {
    team[0][0] = rx; team[0][1] = ry; team[0][2] = rt;
    for (int i = 0; i < 4; ++i) {
        team[i + 1][0] = LAYOUTS[layout][i][0];
        team[i + 1][1] = LAYOUTS[layout][i][1];
        team[i + 1][2] = 0.0;
    }
}

std::array<Pose2D, 5> teamArr(const double team[5][3]) {
    std::array<Pose2D, 5> a;
    for (int i = 0; i < 5; ++i) a[i] = Pose2D{team[i][0], team[i][1], team[i][2]};
    return a;
}
std::array<Vec2, 5> oppArr(const double opp[5][2]) {
    std::array<Vec2, 5> a;
    for (int i = 0; i < 5; ++i) a[i] = Vec2{opp[i][0], opp[i][1]};
    return a;
}

std::string fmtTeamRobotDir(int lay, double rx, double ry, double rt,
                            double dpx, double dpy, double s) {
    char buf[256];
    std::snprintf(buf, sizeof buf,
        "layout=%d robot=(%.0f,%.0f,%.3f) dir=(%.0f,%.0f) samespeed=%.0f",
        lay, rx, ry, rt, dpx, dpy, s);
    return buf;
}

} // namespace

int main() {
    avoidold::init();

    Stat sSelf{"avoidSelfRobots (AvoidSelfRobots)"};
    Stat sSelfM{"avoidSelfRobotsM(AvoidSelfRobotsM)"};
    Stat sBump{"avoidSelfBump   (AvoidSelfBump)"};
    Stat sBall{"avoidBall       (AvoidBall)"};
    Stat sOpp{"avoidOpponents  (AvoidOpponentRobots)"};
    Stat sAll{"avoidAllRobots  (AvoidALLRobots)"};
    Stat sAllM{"avoidAllRobotsM (AvoidALLRobotsM)"};

    const double SAMESPEEDS[] = {60, 70};

    // ---- 队友聚类避障：SelfRobots / SelfRobotsM / AvoidSelfBump ----
    for (int lay = 0; lay < 4; ++lay)
      for (double rx : RX) for (double ry : RY) for (double rt : RT)
        for (auto& d : DP) for (double sp : SAMESPEEDS) {
            // 跳过 robot≈directionPt 退化(距离≈0 → toPositionPD 退化,非避障几何,越权)
            if (std::hypot(d[0] - rx, d[1] - ry) < 2.0) continue;
            double team[5][3]; makeTeam(lay, rx, ry, rt, team);
            auto ta = teamArr(team);
            Pose2D robot{rx, ry, rt};
            Vec2 dir{d[0], d[1]};
            std::string in = fmtTeamRobotDir(lay, rx, ry, rt, d[0], d[1], sp);

            {   WheelVelocity nw{}; bool tr = fira::strategy::avoidTeammates(robot, ta, 0, dir, sp, nw);
                auto ow = avoidold::avoidSelfRobots(0, team, d[0], d[1], sp);
                record(sSelf, tr, nw, ow, in); }
            {   WheelVelocity nw{}; bool tr = fira::strategy::avoidSelfRobotsM(robot, ta, 0, dir, sp, nw);
                auto ow = avoidold::avoidSelfRobotsM(0, team, d[0], d[1], sp);
                record(sSelfM, tr, nw, ow, in); }
        }

    // ---- AvoidSelfBump：需 base 轮速；flag 0/1；base +30 / -30 两种 ----
    for (int lay = 0; lay < 4; ++lay)
      for (double rx : RX) for (double ry : RY) for (double rt : RT)
        for (int flag = 0; flag <= 1; ++flag)
          for (double base : {30.0, -30.0}) {
            double team[5][3]; makeTeam(lay, rx, ry, rt, team);
            auto ta = teamArr(team);
            Pose2D robot{rx, ry, rt};
            char buf[128]; std::snprintf(buf, sizeof buf,
                "layout=%d robot=(%.0f,%.0f,%.3f) flag=%d base=%.0f", lay, rx, ry, rt, flag, base);
            WheelVelocity nw{base, base};
            bool tr = fira::strategy::avoidSelfBump(robot, ta, 0, flag, nw);
            auto ow = avoidold::avoidSelfBump(0, team, flag, base, base);
            record(sBump, tr, nw, ow, buf);
        }

    // ---- AvoidBall：触发条件 fabs(ry-by)<20 && bx<rx<bx+40 && px<bx。
    // 直接围绕球构造 robot(球右侧 10..35cm)与左侧 target，覆盖 det3 三支(近上/近下/中)。
    const double BALLS[][2] = {{110, 12}, {110, 90}, {110, 168}, {60, 90}, {160, 40}};
    const double DXR[] = {10, 22, 35};       // robot 在球右侧偏移
    const double DYR[] = {-15, 0, 15};       // robot 相对球的纵向偏移(|.|<20)
    const double TPT[][2] = {{20, 60}, {20, 120}, {40, 90}}; // px<bx 的目标(纵向不同)
    for (auto& b : BALLS) for (double dxr : DXR) for (double dyr : DYR)
      for (double rt : RT) for (auto& p : TPT) {
        double rx = b[0] + dxr, ry = b[1] + dyr;
        Pose2D robot{rx, ry, rt};
        Vec2 ball{b[0], b[1]}, pt{p[0], p[1]};
        char buf[192]; std::snprintf(buf, sizeof buf,
            "robot=(%.1f,%.1f,%.3f) ball=(%.0f,%.0f) tpt=(%.0f,%.0f)",
            rx, ry, rt, b[0], b[1], p[0], p[1]);
        WheelVelocity nw{0, 0};
        bool tr = fira::strategy::avoidBall(robot, ball, pt, nw);
        auto ow = avoidold::avoidBall(rx, ry, rt, b[0], b[1], p[0], p[1], 0, 0);
        record(sBall, tr, nw, ow, buf);
    }

    // ---- AvoidSelfBump 触发：把一队友放到 robot 正前方 3..6cm(机器人系)。
    // 障碍在机器人系 (dx=前向, dy=侧向) |dx|<7 && |dy|<8 时触发差速。
    for (double rx : RX) for (double ry : RY) for (double rt : RT)
      for (double fwd : {3.0, 5.0}) for (double lat : {-3.0, 0.0, 3.0})
        for (int flag = 0; flag <= 1; ++flag)
          for (double base : {30.0, -30.0}) {
            // 机器人系前向 = theta 方向, 侧向 = theta+PI/2 方向
            double ct = std::cos(rt), st = std::sin(rt);
            double ox = rx + fwd * ct - lat * st;
            double oy = ry + fwd * st + lat * ct;
            double team[5][3] = {
                {rx, ry, rt}, {ox, oy, 0}, {205.3, 10.3, 0}, {5.3, 175.3, 0}, {5.3, 10.3, 0}};
            auto ta = teamArr(team);
            Pose2D robot{rx, ry, rt};
            char buf[160]; std::snprintf(buf, sizeof buf,
                "robot=(%.0f,%.0f,%.3f) fwd=%.0f lat=%.0f flag=%d base=%.0f",
                rx, ry, rt, fwd, lat, flag, base);
            WheelVelocity nw{base, base};
            bool tr = fira::strategy::avoidSelfBump(robot, ta, 0, flag, nw);
            auto ow = avoidold::avoidSelfBump(0, team, flag, base, base);
            record(sBump, tr, nw, ow, buf);
        }

    // ---- opponents / all / allM：对手布局(numOpp=5) ----
    for (int ol = 0; ol < 3; ++ol)
      for (int lay = 0; lay < 4; ++lay)
        for (double rx : RX) for (double ry : RY) for (double rt : RT)
          for (auto& d : DP) {
            if (std::hypot(d[0] - rx, d[1] - ry) < 2.0) continue;
            double team[5][3]; makeTeam(lay, rx, ry, rt, team);
            auto ta = teamArr(team);
            auto oa = oppArr(OPP_LAYOUTS[ol]);
            Pose2D robot{rx, ry, rt};
            Vec2 dir{d[0], d[1]};
            char buf[224]; std::snprintf(buf, sizeof buf,
                "opp=%d layout=%d robot=(%.0f,%.0f,%.3f) dir=(%.0f,%.0f)",
                ol, lay, rx, ry, rt, d[0], d[1]);
            {   WheelVelocity nw{0, 0};
                bool tr = fira::strategy::avoidOpponents(robot, oa, 5, dir, nw);
                auto ow = avoidold::avoidOpponents(rx, ry, rt, OPP_LAYOUTS[ol], 5, d[0], d[1], 60, 0, 0);
                record(sOpp, tr, nw, ow, buf); }
            {   WheelVelocity nw{0, 0};
                bool tr = fira::strategy::avoidAllRobots(robot, ta, 0, oa, 5, dir, 70, nw);
                auto ow = avoidold::avoidAllRobots(0, team, OPP_LAYOUTS[ol], 5, d[0], d[1], 70, 0, 0);
                record(sAll, tr, nw, ow, buf); }
            {   WheelVelocity nw{0, 0};
                bool tr = fira::strategy::avoidAllRobotsM(robot, ta, 0, oa, 5, dir, 70, 0, nw);
                auto ow = avoidold::avoidAllRobotsM(0, team, OPP_LAYOUTS[ol], 5, d[0], d[1], 70, 0, 0, 0);
                record(sAllM, tr, nw, ow, buf); }
        }

    Stat* all[] = {&sSelf, &sSelfM, &sBump, &sBall, &sOpp, &sAll, &sAllM};
    int gtot = 0, gagree = 0;
    std::printf("== avoid_diff 原语级避障差分 ==\n");
    for (Stat* s : all) {
        gtot += s->total; gagree += s->agree;
        double pct = s->total ? 100.0 * s->agree / s->total : 0.0;
        std::printf("  %-38s 一致 %5d/%-5d = %6.2f%%  (触发 %d)\n",
                    s->name, s->agree, s->total, pct, s->triggered);
        if (s->haveFirst)
            std::printf("      首分歧: %s\n        新(L,R)=(%.4f,%.4f)  旧(L,R)=(%.4f,%.4f)\n",
                        s->firstInput.c_str(), s->nl, s->nr, s->ol, s->or_);
    }
    std::printf("  ----------------------------------------\n");
    std::printf("  总计 一致 %d/%d = %.2f%%\n", gagree, gtot,
                gtot ? 100.0 * gagree / gtot : 0.0);
    return 0;
}
