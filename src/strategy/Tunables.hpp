#pragma once
/// @file Tunables.hpp
/// @brief 策略可调参数层 —— 进化自博弈的"基因"落点。
/// @date 2026-07-14
///
/// 【原则】每个字段的默认值 = 忠实旧版的字面常量。默认状态下全部回归
/// (golden/decision_diff/frame_diff)逐位不变——本层只是把散落的字面量
/// 提为可注入变量, 不改变任何缺省行为。
///
/// 【用途】tests/match_sim 的进化模式(evolve)把这里当基因向量: 变异 → 对打
/// 评估 → 留强。基因 v1(MotionParams)被实验证明不被实战消费(忠实原语内部
/// 硬编旧常数); v2 即本层——每个字段都被策略每帧真实读取。
///
/// 【sim2real】进化出的参数是"仿真物理下"的最优, 上真车前必须实测复验。
namespace fira::strategy {

struct Tunables {
    // ── 射门 ──
    double endVXishu    = 1.1;   // 旧 End_vxishu: 末端射门整体速度系数(sSpeed=120×它)
    int    windupFrames = 48;    // 旧 timelimit: 蓄力斜坡帧数(越小蓄力越快)
    int    shootLoops   = 5;     // 旧 Vect_MidShoot1 for(t=1..5): 每帧 fyp 调用次数(=蓄力倍率)
    // ── 接近 ──
    double approachGain = 1.2;   // 旧 v_xishu: CS 接近族整体速度系数
    // ── 防守 ──
    double fullbackSpeed = 80.0; // 旧 case32/33 ToPositionN(...,80): 后卫/协防驱动速度
    // ── 守门 ──
    double goalieSpeed     = 75.0;  // decisiondata[12][2]
    double goalieMoveSpeed = 75.0;  // decisiondata[12][3]
    // ── 站位(基因空间v3, 2026-07-15) ──
    // 失败回放进化v1阴性结果实锤: 失球多为站位级失败, 速度系数基因够不着。
    double fullbackX = 20.0;  // 旧 [32][0]=[33][0]: 后卫/帮助后卫线 x(孪生同动)
    double guardMidX = 38.0;  // 旧 [15][0]=[16][0]: 大禁区上/下护球线 x
    // ── 站位表基因组 L1(行为级基因第一阶, 2026-07-16 晚) ──
    // 参数级天花板实锤后(维持原表最优≈忠实), 把角色函数内写死的站位几何提为
    // 基因: 防守带在哪儿站、进攻协助埋伏多远——这才是"行为"的骨架坐标。
    // 默认全=忠实字面量(金标逐位不动); 界在驱动器与此镜像, 含规则红线。
    double guardUpBandLo = 87.0;   // 旧 [15][2] YDN15: 大禁区上护球带下界
    double guardUpBandHi = 133.0;  // 旧 [15][1] YUP15: 大禁区上护球带上界
    double guardDnBandLo = 48.0;   // 旧 [16][2] YDN16: 大禁区下护球带下界
    double guardDnBandHi = 92.0;   // 旧 [16][1] YUP16: 大禁区下护球带上界
    double vertGuardUpY  = 133.0;  // 旧 [27][1] Y27: 上垂直防守进逻线 y
    double vertGuardDnY  = 47.0;   // 旧 [22][1] Y22: 下垂直防守进逻线 y
    double vertGuardXLim = 35.0;   // 旧 [22][2]=[27][2]: 垂直防守外推极限(红线≤40<禁区41)
    double assistLagX    = 35.0;   // 旧 [66/67][0] NUMBERLAX: 协助射门滞后 x 偏移
    double assistLagY    = 30.0;   // 旧 case66/67 调用点 ±30: 协助射门侧向偏移
    double assistShootDist     = 40.0;  // 旧 case68 targetball.x-40: 全场协助埋伏距离(远/中场)
    double assistShootDistNear = 32.0;  // 旧 case68 targetball.x-32: 埋伏距离(近场 ptflag 路径)
    // ── 动态防守包门控(2026-07-23 真机对打实锤: 双护卫在大禁区前沿站成直线,
    // 球一过线即失防——禁区回避规则还拦着不让追)。>0.5 启用: 护球线随球退
    // (球永不在身后)+梯次拆直线+球进禁区近侧追防/远侧封门+禁区≤3车红线。
    // 0=关闭(忠实逐位)。r66 联赛基因候选; 现场试用可在 tunables.ini/冠军档加行。──
    double guardBallSide = 0.0;
    // ── 慢层门控(2026-07-25, 用户令"快层改慢层"): >0.5 时策略矩阵改为"锁存式"——
    // φ只在 OpponentModel 离散原型(已带滞回)稳定切换时才重采样并锁存, 原型内恒定
    // →参数不再逐帧抖动("每秒都在变"); conf 仍用实时 obsConf(感知不到→衰0→逐位
    // 忠实)。0=逐帧连续快层(原样)。非基因固定键, 不进矩阵、不占 kPolicyOut。──
    double slowLayer = 0.0;
    // 执行层修复包三开关(2026-07-27, 用户令"恢复原版阵型+保留三修复"): 独立于
    // guardBallSide(v4阵型包)——原版防守站位下也可单独启用。默认0=逐位原版。
    double fixCorner = 0.0;   // 角落解围仲裁(球死我方角/边>0.8s派最近车清球反击)
    double fixShoot  = 0.0;   // 门前收尾(csApproach绕门心, 治球被横抹到门柱)+poach预判提前量
    double fixFinish = 0.0;   // 临门果断补射(球卡对方门口>0.6s满速怼入)
    double fixSetpiece = 0.0; // 定位球包: 点球主罚瞄门将另一侧角 + 其余车冻结(球动/10s解禁, 规则合规)
    double fixStable = 0.0;   // 稳定性四件套: zone滞回+角色集防弹回(治震荡)+开球窗防呆+门将贴墙自救+68补避让+环卡自适应
    double nepMaxD = 10.0;      // newEndProcess出脚窗·贴球距离上限(原版10; 赛后主线A①:
                                // 真机噪声下窗过窄=贴球45.8%却拿不下来, 部署档放宽到12)
    double nepMaxE = 3.0;       // 同·横向偏差上限(原版3.0; 部署档4.5——"少修角早出脚")
    double fixCurve = 0.0;      // 近球接近几何根治(2026-07-28 用户令"根治"): csCurveShootFball
                                // 近球段(<34cm)自引用目标(cs_circlePt随车滑移)+速度地板38+转向限幅
                                // →最小转弯半径>车球距=墙边绕圈晃动。换收敛几何: 球后13cm驻点
                                // (相对球固定)上线→穿球直驱; 远球段/出脚脉冲(nQC+nEP尾)原样。
    double fixApproachPick = 0.0;  // csApproach 两处桩化补完(2026-07-28): shoottime 真表(原桩 dist/50 欠估50×)
                                   // + 一号区取点仲裁(原桩恒选下交点→车在球上侧被迫横穿球路把球拨飞)
    double chargeShot = 0.0;  // 双端直冲射门(2026-07-28 用户提案): 绕后→就近端调角(≤90°)→±满速直冲死角;
                              // 铁律"宁可不射也不把球往西带"——车在球东侧一律先绕后
    // ── v4 全攻全守基因组(2026-07-24 第四批升维: 手调常数→基因, 默认=当日
    // 真机实测手调值=零基因现状; 全部仅在 guardBallSide>0.5 时被消费)──
    double pressShallow = 14.0;  // 拦截手浅层压深(ball.x-此值)
    double pressDeep    = 26.0;  // 拦截手深层压深
    double pressMaxUp   = 72.0;  // 浅层支援上限 x
    double pressMaxDn   = 60.0;  // 深层支援上限 x
    double pressFloorDn = 44.0;  // 深层地板 x(双车贴脸实锤后与浅层38错开)
    double sinkOffset   = 5.0;   // 双卫沉线偏移(ball.x-此值, 下限16.5恒定=门区红线)
    double pushCap      = 58.0;  // 双卫前压上限 x(球进对方半场 clamp(ball.x-72,38,此值))
    double atkDepth     = 48.0;  // 33转攻纵深(ball.x-此值)
    double atkSideOff   = 25.0;  // 33转攻侧偏(反侧±此值)
    double atkArmX      = 115.0; // 33转攻挂载线(球x>此值评估; 摘载=此值-10)
    double atkOppBack   = 3.0;   // 回防判定门(球后卫侧对手≤round(此值)即前插)
};

/// 当前生效参数(默认=忠实)。策略层各消费点读它。
const Tunables& tun();

/// 注入参数(match_sim 进化/实战调参用)。engine.reset 不复位——由调用方管理。
// ══ 条件化策略矩阵(世界模型v2 封顶件, 2026-07-16; L2 动静统一升维 2026-07-18) ══
// 参数(每帧) = clamp( 静态基线 + conf × (W·φ + b) )
//   φ[12] = 8 阵型聚合特征 + 4 逐对手运动学池化(OpponentEstimate, 归一化);
//   conf  = est.obsConf ∈[0,1], 全盲→0 ⇒ 参数逐位=静态基线(硬契约, 有单测);
//   静态基线 = setTunables 注入的静层快照(L1 站位签名全盲也在场), 缺省=忠实;
//   基因  = W(20×12)+b(20) = 260 维, 全零 ≡ 恒静态; 静层亦=忠实 ⇒ 恒忠实(锚点)。
// L1平台期(r49对r31死平 23:24)后升维: 11 个站位基因由静态常量升为"静态基线+
// conf 门控动态增量"——动静两层同一矩阵, 旧 117 维档(行0-8)是行9-19全零的特例。
// v3 升维(2026-07-24 第四批): 20 行→31 行(+11 v4全攻全守键), 403 维。
static constexpr int kPolicyFeat = 12, kPolicyOut = 31, kPolicyGenes = kPolicyOut * kPolicyFeat + kPolicyOut;
// 历史档布局常量(W 行主序 ⇒ 平坦前缀跨代兼容, 偏置段整体平移):
//   9 行/117 维(r5-r19) 与 20 行/260 维(r20-r71)。加载器按 policyRows 声明或
//   p 键计数自动识别并零填充升维(零增量行 = conf门控恒零 = 静态基线现状)。
static constexpr int kPolicyOutLegacy = 9,
                     kPolicyGenesLegacy = kPolicyOutLegacy * kPolicyFeat + kPolicyOutLegacy;
static constexpr int kPolicyOutV2 = 20,
                     kPolicyGenesV2 = kPolicyOutV2 * kPolicyFeat + kPolicyOutV2;
struct PolicyMatrix {
    bool   active = false;
    double W[kPolicyOut][kPolicyFeat] = {};
    double b[kPolicyOut] = {};
};
void setPolicyMatrix(const PolicyMatrix& p);   ///< 注入(active=true 生效)
const PolicyMatrix& policyMatrix();

// 快层诊断快照(2026-07-24, 用户令"让黑箱开口"): applyPolicyMatrix 每帧填,
// 供引擎限流打点——观测动层(conf×W·φ)到底把31个参数从静层基线调到哪里。
// 纯观测, 不参与决策(不注册ctx, 自博弈互相覆盖无害)。
struct PolicyDiag {
    bool   valid = false;
    double conf  = 0.0;
    double base[kPolicyOut]   = {};   // 静层基线(conf=0 时的值)
    double actual[kPolicyOut] = {};   // 动层叠加+钳制后的实际值
};
const PolicyDiag& policyDiag();
/// 由感知估计+置信度计算本帧参数并直写生效层(不经 setTunables——静层快照
/// 保持不动, 防逐帧复利漂移)。conf=0 ⇒ 逐位=静层快照(缺省=忠实)。
/// est 为 OpponentEstimate 的特征字段(避免头文件环依赖, 传原始数组)。
void applyPolicyMatrix(const double phi[kPolicyFeat], double conf);

void setTunables(const Tunables& t);

/// 复位为忠实默认。
void resetTunables();

} // namespace fira::strategy
