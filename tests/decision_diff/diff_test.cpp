/// @file diff_test.cpp
/// @brief 决策级差分工装 — 旧版(oldref_decision) vs 新版(src/strategy) 同输入对比
/// 对比: charPerformance↔computeRolePerformance, charAllot↔allocateRoles,
///       taskDecompose↔selectFormation, formInterpret↔interpretFormation
#include "oldref_decision.hpp"
#include "strategy/RoleAllocator.hpp"
#include "strategy/FormationManager.hpp"
#include <cstdio>
#include <cstdarg>
#include <cmath>
#include <map>
#include <string>
#include <vector>
#include <array>

using namespace fira;
using fira::StartMode;
using fira::StartState;

// 新版跨帧状态(RoleAllocator.cpp 文件级全局, 非 static) — 每组输入前重置
namespace fira::strategy {
extern std::array<int, 5> g_prevAssignments;
extern bool g_prevValid;
}
static void resetNew() {
    strategy::g_prevAssignments = {0, 0, 0, 0, 0};
    strategy::g_prevValid = false;
}

// ───── 输入网格 ─────
static const double BX[] = {10, 25, 40, 60, 80, 110, 140, 170, 200, 210};
static const double BY[] = {15, 45, 90, 135, 165};

// 4 套车位布局 (车1..5), theta=0
static const double LAYOUTS[4][5][2] = {
    // 全后场
    {{15, 90}, {25, 60}, {25, 120}, {35, 90}, {10, 90}},
    // 散开
    {{30, 40}, {70, 140}, {110, 90}, {160, 50}, {12, 92}},
    // 全前场
    {{150, 60}, {170, 120}, {190, 90}, {130, 90}, {15, 88}},
    // 贴边
    {{5, 5}, {215, 175}, {5, 175}, {215, 5}, {110, 5}},
};

static const int ROLES[] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,
                            21,22,23,24,25,26,27,28,29,30,31,32,33,
                            38,39,40,41,42,43,44,45,46,47,48,50,
                            60,61,62,63,64,65,66,67,68};

// ───── 不一致折叠统计 ─────
struct Bucket {
    long count = 0;
    std::vector<std::string> examples;   // 最多存 3 条
    void add(const std::string& ex) {
        ++count;
        if (examples.size() < 3) examples.push_back(ex);
    }
};
static std::map<std::string, Bucket> g_buckets;
static long g_total = 0, g_match = 0;
static FILE* g_rep = nullptr;

static void P(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt); vfprintf(stdout, fmt, ap); va_end(ap);
    va_list ap2; va_start(ap2, fmt); vfprintf(g_rep, fmt, ap2); va_end(ap2);
}

static void record(bool ok, const std::string& key, const std::string& ex) {
    ++g_total;
    if (ok) ++g_match;
    else g_buckets[key].add(ex);
}

static void flushSection(const char* name, long total, long match) {
    P("\n== %s: %ld 组, 一致 %ld, 不一致 %ld (一致率 %.2f%%) ==\n",
      name, total, match, total - match, total ? 100.0 * match / total : 100.0);
    for (auto& kv : g_buckets) {
        P("  [%s] x%ld\n", kv.first.c_str(), kv.second.count);
        for (auto& e : kv.second.examples) P("      e.g. %s\n", e.c_str());
    }
    g_buckets.clear();
}

// 构造旧版 state: 静止球或朝我方(-x)匀速运动球
static olddec::State makeState(double bx, double by, int layout, bool moving) {
    olddec::State s;
    s.ball = {bx, by};
    for (int i = 0; i < 16; ++i)
        s.oldBallPt[i] = moving ? olddec::dbPOINT{bx - i * 1.0, by}
                                : olddec::dbPOINT{bx, by};
    for (int i = 0; i < 5; ++i)
        s.Robot[i + 1] = {LAYOUTS[layout][i][0], LAYOUTS[layout][i][1], 0.0};
    // 对手固定布局(前场)
    static const double OPP[5][2] = {{200,90},{180,60},{180,120},{150,90},{215,90}};
    for (int i = 0; i < 5; ++i)
        s.OpponentRobot[i + 1] = {OPP[i][0], OPP[i][1], 0.0};
    if (moving) {   // 轨迹 = 过 (bx-6,by),(bx,by) 的水平线; 速度 1 格/帧
        olddec::dbPOINT p1{bx - 6, by}, p2{bx, by};
        s.ballFormu = {p2.y - p1.y, p1.x - p2.x, p2.x * p1.y - p1.x * p2.y};
        s.ballVelocity = 1.0;
    }
    return s;
}
static BallForecast makeForecast(double bx, double by, bool moving) {
    BallForecast f{};
    if (moving) {
        f.trajectory = {0.0, -6.0, 6.0 * by};   // 与旧版 StdLineForm 结果逐位一致
        f.velocity = 1.0;
        f.angle = 0.0;
        f.position = {bx, by};
    }
    return f;
}

// ─────────────────────────────────────────────
//  A. charPerformance ↔ computeRolePerformance
// ─────────────────────────────────────────────
static void testPerformance() {
    long t0 = g_total, m0 = g_match;
    for (int role : ROLES)
    for (int bi = 0; bi < 10; ++bi)
    for (int bj = 0; bj < 5; ++bj)
    for (int L = 0; L < 4; ++L)
    for (int mv = 0; mv < 2; ++mv) {
        double bx = BX[bi], by = BY[bj];
        olddec::State s = makeState(bx, by, L, mv);
        olddec::setState(s);
        BallForecast fc = makeForecast(bx, by, mv);
        bool flag1 = mv != 0;   // charPerformance 规则: [0].x>[3].x>[6].x
        // 评分层决策全局: 对手位置+defendmount 双侧同灌(新 case32 忠实版读它们)
        std::array<Vec2, 5> opArr;
        for (int i = 0; i < 5; ++i)
            opArr[i] = {s.OpponentRobot[i + 1].x, s.OpponentRobot[i + 1].y};
        strategy::setAllocatorContext(opArr, s.defendmount);
        // 角色 33 依赖 32 写入的 secondpt1 → 与旧 charAllot 一样, 先评 32 再评 33(双侧)
        for (int r = 1; r <= 5; ++r) {
            resetNew();
            Pose2D pose{LAYOUTS[L][r - 1][0], LAYOUTS[L][r - 1][1], 0.0};
            if (role == 33) {
                (void)olddec::run_charPerformance(32, &s.Robot[r], r);
                (void)strategy::computeRolePerformance(32, pose, r - 1,
                          {bx, by}, {0, 0}, fc, flag1);   // 写 g_secondpt1(镜像旧侧)
            }
            double ov = olddec::run_charPerformance(role, &s.Robot[r], r);
            double nv = strategy::computeRolePerformance(role, pose, r - 1,
                            {bx, by}, {0, 0}, fc, flag1);
            bool ok = std::fabs(ov - nv) <= 1e-6 * std::max(1.0, std::fabs(ov));
            char key[64], ex[160];
            snprintf(key, sizeof key, "role=%d", role);
            snprintf(ex, sizeof ex,
                     "ball=(%g,%g) L%d mv%d rb%d pos=(%g,%g): old=%.6f new=%.6f",
                     bx, by, L, mv, r, pose.x, pose.y, ov, nv);
            record(ok, key, ex);
        }
    }
    flushSection("charPerformance vs computeRolePerformance",
                 g_total - t0, g_match - m0);
}

// ─────────────────────────────────────────────
//  B. charAllot ↔ allocateRoles (同一角色数组喂双方)
// ─────────────────────────────────────────────
static void testAllot() {
    long t0 = g_total, m0 = g_match;
    static const int FORMS[] = {1,2,3,6,7,10,11,13,15,16,17,19,22,26,31,
                                100,101,102,103,104,105,106,107,108,109};
    for (int f : FORMS)
    for (int bi = 0; bi < 10; ++bi)
    for (int bj = 0; bj < 5; ++bj)
    for (int L = 0; L < 4; ++L) {
        double bx = BX[bi], by = BY[bj];
        olddec::State s = makeState(bx, by, L, false);
        olddec::setState(s);
        int form[6];
        olddec::run_formInterpret(f, form);     // 旧版角色数组作为共同输入
        olddec::setState(s);                    // 清 charAllot 帧内状态
        int order[6];
        olddec::run_charAllot(form, order);

        resetNew();
        std::array<Vec2, 5> opArr;
        for (int i = 0; i < 5; ++i)
            opArr[i] = {s.OpponentRobot[i + 1].x, s.OpponentRobot[i + 1].y};
        strategy::setAllocatorContext(opArr, s.defendmount);   // 新 case32 忠实版读对手/defendmount
        std::array<int, 5> roles = {form[1], form[2], form[3], form[4], 12};
        std::array<Pose2D, 5> poses;
        for (int i = 0; i < 5; ++i)
            poses[i] = {LAYOUTS[L][i][0], LAYOUTS[L][i][1], 0.0};
        std::array<Vec2, 5> tgts{};
        std::array<int, 5> asg = {-1, -1, -1, -1, -1};
        strategy::allocateRoles(roles, poses, {bx, by}, tgts, asg,
                                BallForecast{}, false);
        bool ok = true;
        for (int k = 0; k < 5; ++k) if (asg[k] != order[k + 1] - 1) ok = false;
        char key[64], ex[200];
        snprintf(key, sizeof key, "form=%d roles=%d/%d/%d/%d",
                 f, form[1], form[2], form[3], form[4]);
        snprintf(ex, sizeof ex,
                 "ball=(%g,%g) L%d: old order=%d,%d,%d,%d,%d new=%d,%d,%d,%d,%d",
                 bx, by, L, order[1]-1, order[2]-1, order[3]-1, order[4]-1, order[5]-1,
                 asg[0], asg[1], asg[2], asg[3], asg[4]);
        record(ok, key, ex);
    }
    flushSection("charAllot vs allocateRoles", g_total - t0, g_match - m0);
}

// ─────────────────────────────────────────────
//  C. taskDecompose ↔ selectFormation
// ─────────────────────────────────────────────
static void testTaskDecompose() {
    long t0 = g_total, m0 = g_match;
    // 非开球: dmformNo = 区号
    for (int z = 1; z <= 32; ++z) {
        olddec::State s;   // IsStart=0
        olddec::setState(s);
        int ov = olddec::run_taskDecompose(z);
        int nv = strategy::selectFormation(z, StartMode::NormalStart,
                                           StartState::Attack, false);
        char ex[96]; snprintf(ex, sizeof ex, "zone=%d: old=%d new=%d", z, ov, nv);
        record(ov == nv, "non-kickoff", ex);
    }
    // 开球第一帧: IsStart=1, timer=0
    static const char* MN[] = {"NormalStart","PenaltyKick","GoalKick","FreeKick","FreeBall"};
    for (int mode = 0; mode <= 4; ++mode)
    for (int st = 0; st <= 1; ++st)
    for (int dqd = 0; dqd <= 2; ++dqd) {
        olddec::State s;
        s.IsStart = 1; s.timer = 0; s.starttimer = 0;
        s.DEStartMode = mode; s.DEStartState = st; s.DEDQDirect = dqd;
        olddec::setState(s);
        int ov = olddec::run_taskDecompose(5);
        int nv = strategy::selectFormation(5, static_cast<StartMode>(mode),
                                           static_cast<StartState>(st), true, dqd);
        char key[96], ex[128];
        snprintf(key, sizeof key, "kickoff mode=%s state=%d", MN[mode], st);
        snprintf(ex, sizeof ex, "dqd=%d: old=%d new=%d", dqd, ov, nv);
        record(ov == nv, key, ex);
    }
    flushSection("taskDecompose vs selectFormation", g_total - t0, g_match - m0);
}

// ─────────────────────────────────────────────
//  C2. 开球窗口逐帧时序: 旧 taskDecompose(IsStart/timer/timelimit 状态机本体)
//      vs 新引擎镜像公式(StrategyEngine 阶段2.5 + selectFormation startTimer)
// ─────────────────────────────────────────────
static void testStartWindowTiming() {
    long t0 = g_total, m0 = g_match;
    static const char* MN[] = {"NormalStart","PenaltyKick","GoalKick","FreeKick","FreeBall"};
    for (int mode = 0; mode <= 4; ++mode)
    for (int st = 0; st <= 1; ++st)
    for (int dqd = 0; dqd <= 2; ++dqd) {
        // 旧侧: 初始化一次, 之后逐帧调用让其内部 timer++/IsStart 自然演化
        olddec::State s;
        s.IsStart = 1; s.timer = 0; s.starttimer = 0;
        s.DEStartMode = mode; s.DEStartState = st; s.DEDQDirect = dqd;
        olddec::setState(s);
        // 新侧镜像: StrategyEngine 阶段2.5 的 timelimit 表 + selectFormation(timer)
        int timelimit;
        if (mode == 1)      timelimit = (st != 0) ? 30 : 35;   // PK: 守30/攻35
        else if (mode == 2) timelimit = 40;                    // GoalKick
        else if (mode == 0) timelimit = 40;                    // NormalStart
        else                timelimit = 80;                    // FreeKick/FreeBall
        bool allOk = true; int badFrame = -1, ovBad = 0, nvBad = 0;
        for (int frame = 1; frame <= 95; ++frame) {
            int ov = olddec::run_taskDecompose(5);
            int nv = (frame >= timelimit)
                ? 5
                : strategy::selectFormation(5, static_cast<StartMode>(mode),
                                            static_cast<StartState>(st), true,
                                            dqd, frame);
            if (ov != nv && allOk) { allOk = false; badFrame = frame; ovBad = ov; nvBad = nv; }
            record(ov == nv, "start-window", "");
        }
        if (!allOk) {
            char ex[128];
            snprintf(ex, sizeof ex, "mode=%s st=%d dqd=%d 首个分歧帧%d: old=%d new=%d",
                     MN[mode], st, dqd, badFrame, ovBad, nvBad);
            record(false, "start-window-detail", ex);
        }
    }
    flushSection("开球窗口逐帧时序(95帧×30组合)", g_total - t0, g_match - m0);
}

// ─────────────────────────────────────────────
//  D. formInterpret ↔ interpretFormation
// ─────────────────────────────────────────────
static void testFormInterpret() {
    long t0 = g_total, m0 = g_match;
    static const int DOWNS[][2] = {{0,0},{1,0},{-1,0},{0,1}};  // (down, flag1)
    for (int f = 0; f <= 109; ++f) {
        if (f > 32 && f < 100) continue;
        for (auto& df : DOWNS)
        for (int wf = 0; wf <= 1; ++wf)
        for (int st = 0; st <= 1; ++st)
        for (int bi = 0; bi < 10; ++bi)
        for (int bj = 0; bj < 5; ++bj) {
            int down = df[0], flag1 = df[1];
            double bx = BX[bi], by = BY[bj];
            olddec::State s = makeState(bx, by, 0, false);
            s.iWarningFlag = wf;
            s.DEStartState = st;
            s.m_chgCharacter = 0;
            // 按旧 formInterpret 的判定规则伪造球历史
            for (int i = 0; i < 16; ++i) s.oldBallPt[i] = {bx, by};
            if (flag1) { s.oldBallPt[3].x = bx - 1; s.oldBallPt[6].x = bx - 2; }
            if (down == 1)  { s.oldBallPt[3].y = by - 1; s.oldBallPt[6].y = by - 1; }
            if (down == -1) { s.oldBallPt[3].y = by + 1; s.oldBallPt[6].y = by + 1; }
            olddec::setState(s);
            int form[6];
            olddec::run_formInterpret(f, form);
            auto nr = strategy::interpretFormation(f, wf, down, flag1, {bx, by},
                                                   static_cast<StartState>(st));
            bool ok = true;
            for (int k = 0; k < 5; ++k) if (nr[k] != form[k + 1]) ok = false;
            char key[64], ex[180];
            snprintf(key, sizeof key, "form=%d wf=%d down=%d flag1=%d", f, wf, down, flag1);
            snprintf(ex, sizeof ex,
                     "ball=(%g,%g) st=%d: old=%d,%d,%d,%d,%d new=%d,%d,%d,%d,%d",
                     bx, by, st, form[1], form[2], form[3], form[4], form[5],
                     nr[0], nr[1], nr[2], nr[3], nr[4]);
            record(ok, key, ex);
        }
    }
    flushSection("formInterpret vs interpretFormation", g_total - t0, g_match - m0);
}

int main() {
    g_rep = fopen("tests/decision_diff/report.txt", "w");
    if (!g_rep) { fprintf(stderr, "cannot open report.txt\n"); return 2; }
    olddec::init();
    P("决策级差分报告 — 旧版(陈旭东) vs 新版(src/strategy)\n");
    testPerformance();
    testAllot();
    testTaskDecompose();
    testStartWindowTiming();
    testFormInterpret();
    P("\n== 总计: %ld 组, 一致 %ld, 不一致 %ld ==\n", g_total, g_match, g_total - g_match);
    fclose(g_rep);
    return 0;
}
