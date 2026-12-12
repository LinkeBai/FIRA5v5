#pragma once
/// @file oldref_frame.hpp
/// @brief 旧版(陈旭东)整条每帧决策链的黄金参照 —— 干净 POD 接口。
///
/// 实现(oldref_frame.cpp)是【唯一】include 旧版头(DecisionMakingx.h, 全局类型
/// dbPOINT/RobotInford...)的编译单元, 内部持一个 CDecisionMakingx 实例, 每帧把
/// 世界系场景灌进旧全局并调用 Startx()→MiroSot_DecisionMaking()→...→actProcess(),
/// 再读回 rbV[1..5]。所有旧版跨帧 static/成员天然在该实例上逐帧演化(不重置)。
///
/// 本头【不含】任何旧版类型, 只暴露 double 数组, 供 frame_diff.cpp(用 fira:: 类型)
/// 安全链接, 避免两套同名结构体 ODR 冲突。
///
/// 坐标约定(与新版 VisionResult 喂法对齐, 见 oldref_frame.cpp 注释):
///   传入均为【世界系】(y 向上, theta 弧度, 标准数学向); 内部转成旧版 Startx 期望的
///   【图像系 + 角度制】再灌入, 使旧版内部翻转后恢复出与新版 preProcess 完全相同的
///   世界位姿。两侧因此在同一世界坐标系里做决策, 差异即真差异。

namespace oldframe {

struct WheelOut { double left = 0.0, right = 0.0; };

/// 一次性初始化: 构造旧决策对象(会跑 Initialize() 建评分表), 载入 decisiondata.dat,
/// 设定 左半场 / NormalStart / Attack / 非开球(IsStart=0) 配置。
/// @param datPath  decisiondata.dat 路径(默认 tests/frame_diff/oldsrc/decisiondata.dat)
void init(const char* datPath = "tests/frame_diff/oldsrc/decisiondata.dat");

/// 把旧对象所有跨帧状态复位到"刚初始化"(换序列前调用, 与新版 engine.reset() 对齐)。
void reset();


/// 驱动旧版一整帧。
/// @param our   我方 5 车世界位姿, our[i] = {x, y, theta_rad}, i=0..4 对应车 1..5
/// @param opp   对方 5 车世界位置, opp[i] = {x, y}
/// @param ball  球世界位置 {x, y}
void runFrame(const double our[5][3], const double opp[5][2], const double ball[2]);

// ─────────────────────── 归位差分用(RobotReturn2Pt 分支) ───────────────────────

/// 设定开球模式/攻防状态(归位点位表按此分支)。startMode/startState 用旧版宏值:
///   NormalStart=0 PenaltyKick=1 ... ; Attack=0 Defense=1。两侧务必同值。
/// 只改归位相关配置, 不动 nReset(由 runHomeFrame 逐帧显式置 1)。
void setStartConfig(int startMode, int startState);

/// 驱动旧版一整帧的【归位分支】: 置 m_decisionparamter.nReset=1 后调 Startx,
/// 使其内部走 RobotReturn2Pt()(preProcess→建归位点表→ToPositionN+AvoidALLRobots
/// +AvoidBall / 到位则 s_TurnToAnglePD), 读回 rbV[1..5]。调用后把 nReset 复位为 0,
/// 不污染比赛段的 runFrame 路径。喂坐标约定同 runFrame(世界系, 内部翻转后恢复)。
void runHomeFrame(const double our[5][3], const double opp[5][2], const double ball[2]);

/// 读取上一次 runFrame 后 car(1..5) 的左右轮速。
WheelOut wheel(int car);

/// 读取旧对象内部若干调试量(供报告定性), 车号 1..5。
int   roleOfCar(int car);   ///< currentResult[car]: 该车本帧角色号
int   rawRoleOfCar(int car); ///< oldResult[car]: 本帧稳定化前 raw 分配
int   formRole(int slot);    ///< currentForm[slot 1..5]: 本帧角色列表
int   zoneNo();             ///< 本帧 GetAreaNo 结果
int   formNo();             ///< 本帧 dmformNo
int   endProcessFlag();     ///< 旧版 EndProcessFlag(球速/末端锁定相关, 见 bug#3)

// —— 归因诊断用: 旧对象内部【经 Startx 翻转后的世界系】读数, 与新版 robots()/ball_ 同系 ——
void  robotWorld(int car, double& x, double& y, double& theta); ///< Robot[car] 世界位姿
void  ballWorld(double& x, double& y);                          ///< ball 世界位置
double ballVelocity();      ///< ballCharacter.velocity(旧球速估计器读数, 单位 cm/帧)
double ballAngle();         ///< ballCharacter.angle(球轨迹方向, rad)
void   ballFormu(double& a, double& b, double& c);   ///< ballCharacter.Formu 轨迹线 ax+by+c=0
void   pokeDecisionData(int r, int c, double v);  ///< 联赛风格注入: 运行时改旧 decisiondata
double peekDecisionData(int r, int c);
double secondpt();  ///< 旧 secondpt(回归点y)
double robotY1();   ///< 旧 robotY1(协防车y)
double robotY2();   ///< 旧 robotY2(后卫车y)

/// 单 role 探针(实验2用): 直接调旧 charInterpret(1, role, &rbV[1]), 隔离 case 本体。
/// 构造一个【静止球】干净态: 车1=(rx,ry,rt 世界系), 球=(bx,by), 球速历史恒0(velocity=0),
/// EndProcessFlag=0, 其余车/对手置远处(不干扰)。每次调用先 reset(重建对象清跨帧 static)。
/// @return 车1 的左右轮速(out_l/out_r)。
void probeRole(int role, double rx, double ry, double rt,
               double bx, double by, double& out_l, double& out_r);

} // namespace oldframe
