#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
FIRA-5V5 真机比赛·全息诊断自动化 (2026-07-26)
用法: python analyze_match.py <debug_frames目录> [match_record.jsonl]
产出: <debug_frames>/diag_report.txt  (中文报告, 一键跑全套)

诊断流程(我们讨论定的, 全部用【真实位置/轮速/角色】, 不碰误导的阵型站位点target):
 1 基础: 帧数/时长/球控场
 2 角色执行审计: 守门/球退全守/球进有攻/禁区名额帽漏/角色震荡
 3 真实运动: 逐车速率/贴球率/谁在抢球(位置逐帧, 非target)
 4 球停滞&角落: 含【边界钳制识别】(x=220.0或0.0恒定=球出界/进门被钳, 非真卡)
 5 协同: 球在对方半场时压上车数
 6 卡死疑点: 车真实位移<阈值且非贴球(可能真卡)
报告末尾列"需回放深挖的帧段", 供 match_sim replay 定位内部决策。
"""
import json, math, sys, os, statistics

RN={0:"静止",1:"边推",2:"撞墙射",3:"扫球",4:"后卫",5:"上垂防",6:"下垂防",7:"上跟",8:"下跟",
    9:"上挡",10:"下挡",11:"直冲射",12:"守门",13:"上协助",14:"下协助",15:"上护",16:"下护",
    17:"定点防",18:"定点防",19:"定点防",20:"上小垂",21:"下小垂",22:"下垂防",23:"辅防",24:"辅防",
    25:"定点防",26:"扫球",27:"上垂防",28:"角球等",29:"角球等",30:"上斜射",31:"下斜射",32:"后卫",
    33:"助后卫",38:"中场追",39:"自转",40:"前冲",47:"上区跟",48:"下区跟",50:"门前站",60:"全场助",
    66:"上协冲",67:"下协冲",68:"全场射"}
ATK={2,11,30,31,66,67,68,60}
def rn(r): return RN.get(r,f"[{r}]")

def load(path):
    return [json.loads(l) for l in open(path,encoding="utf-8") if l.strip() and not l.startswith("#")]

def car(f,c):
    for o in f["ours"]:
        if o["no"]==c: return o
    return None

def analyze(fdir, mrec=None):
    F=load(os.path.join(fdir,"telemetry.jsonl"))
    n=len(F); R=[]; W=lambda s: R.append(s)
    if n<2:
        open(os.path.join(fdir,"diag_report.txt"),"w",encoding="utf-8").write("遥测为空/过短\n"); return
    t0,t1=F[0]["t"],F[-1]["t"]; dur=t1-t0
    W("="*64); W(f"FIRA-5V5 真机全息诊断  帧数={n} 时长={dur:.1f}s 帧率≈{n/dur:.1f}fps"); W("="*64)

    # 1 球控场
    bx=[f["ball"]["x"] for f in F if f["ball"]["vis"]]
    if bx:
        our=sum(x<110 for x in bx); deep=sum(x>140 for x in bx)
        W(f"\n[1 球控场] 球可见{len(bx)}帧: 我方半场{our*100//len(bx)}% 对方半场{(len(bx)-our)*100//len(bx)}% 深对方(x>140){deep*100//len(bx)}%")

    # 2 角色执行审计
    W("\n[2 角色执行审计]")
    #  守门
    gk={}
    for f in F:
        for o in f["ours"]:
            if o["role"]==12: gk[o["no"]]=gk.get(o["no"],0)+1
    if gk:
        gc=max(gk,key=gk.get); gx=[o["x"] for o in (car(f,gc) for f in F) if o]
        W(f"  守门: 车{gc} {gk[gc]*100//n}% x范围{min(gx):.0f}~{max(gx):.0f} {'✓贴门' if max(gx)<25 else '⚠离门远'}")
    #  名额帽
    mb=mg=ob=og=0
    for f in F:
        nb=sum(o["x"]<35 and abs(o["y"]-90)<40 for o in f["ours"])
        ng=sum(o["x"]<15 and abs(o["y"]-90)<25 for o in f["ours"])
        mb=max(mb,nb); mg=max(mg,ng); ob+=nb>3; og+=ng>1
    W(f"  名额帽: 大禁区峰值{mb}车 超员{ob*100//n}%  门区峰值{mg}车 超员{og*100//n}%  {'✓' if ob==0 and og==0 else '⚠漏(规则大禁区≤3/门区≤1)'}")
    #  球退全守 / 球进有攻
    for lab,cond in [("球退我方(x<95)",lambda b:b<95),("球进对方(x>140)",lambda b:b>140)]:
        rs={}; tot=0
        for f in F:
            if not f["ball"]["vis"] or not cond(f["ball"]["x"]): continue
            for o in f["ours"]:
                if o["no"]==5: continue
                rs[o["role"]]=rs.get(o["role"],0)+1; tot+=1
        top="  ".join(f"{rn(r)}{v*100//max(tot,1)}%" for r,v in sorted(rs.items(),key=lambda x:-x[1])[:5])
        W(f"  {lab}: {top}")
    #  角色震荡(次/秒, 用真时长)
    W("  角色震荡(次/秒):")
    for c in range(1,6):
        ch=0; last=None
        for f in F:
            o=car(f,c)
            if o and o["role"]!=last:
                if last is not None: ch+=1
                last=o["role"]
        rate=ch/dur if dur else 0
        W(f"    车{c}: {ch}次 ({rate:.2f}/s){' ⚠抖' if rate>1.0 else ''}")

    # 3 真实运动(位置逐帧, 不碰target)
    W("\n[3 真实运动] 逐车均速+贴球率+抢球占比:")
    grab={c:0 for c in range(1,6)}
    for f in F:
        if not f["ball"]["vis"]: continue
        best=min((math.hypot(o["x"]-f["ball"]["x"],o["y"]-f["ball"]["y"]),o["no"]) for o in f["ours"])
        grab[int(best[1])]+=1
    gtot=sum(grab.values()) or 1
    for c in range(1,6):
        sp=[]; near=0; tot=0
        for i in range(1,n):
            a,b=car(F[i-1],c),car(F[i],c)
            if a and b: sp.append(math.hypot(b["x"]-a["x"],b["y"]-a["y"]))
            if b and F[i]["ball"]["vis"]:
                tot+=1; near+= math.hypot(b["x"]-F[i]["ball"]["x"],b["y"]-F[i]["ball"]["y"])<20
        W(f"  车{c}: 均速{statistics.mean(sp) if sp else 0:.2f}cm/帧 贴球{near*100//max(tot,1)}% 抢球{grab[c]*100//gtot}%")

    # 4 球停滞&角落(含边界钳制识别)
    W("\n[4 球停滞&角落] (>=25帧球移<6cm; ★x=220.0/0.0恒定=出界/进门被视觉钳, 非真卡):")
    i=0; digdeep=[]
    while i<n:
        if not F[i]["ball"]["vis"]: i+=1; continue
        j=i; b0=F[i]["ball"]
        while j<n and F[j]["ball"]["vis"] and math.hypot(F[j]["ball"]["x"]-b0["x"],F[j]["ball"]["y"]-b0["y"])<6: j+=1
        if j-i>=25:
            seg=F[i:j]; xs=set(round(f["ball"]["x"],1) for f in seg)
            clamp = (b0["x"]>=219.5 or b0["x"]<=0.5) and len(xs)<=2
            nd=min(math.hypot(o["x"]-b0["x"],o["y"]-b0["y"]) for o in F[(i+j)//2]["ours"] if o["no"]!=5)
            tag="★边界钳制(球出界/进门, 无裁判重置=测试假象)" if clamp else ("角落" if (b0["x"]<45 or b0["x"]>175) and (b0["y"]<50 or b0["y"]>130) else "")
            W(f"  帧{F[i]['frame']}-{F[j-1]['frame']}(图f{F[i]['frame']//30:05d}) 球({b0['x']:.0f},{b0['y']:.0f}) 最近车{nd:.0f}cm {tag}")
            if not clamp and nd>25: digdeep.append((F[i]['frame'],F[j-1]['frame'],"球停滞无车近"))
        i=max(j,i+1)

    # 5 协同
    oppf=[f for f in F if f["ball"]["vis"] and f["ball"]["x"]>110]
    if oppf:
        up=[sum(o["no"]!=5 and o["x"]>110 for o in f["ours"]) for f in oppf]
        na=[sum(o["role"] in ATK for o in f["ours"]) for f in oppf]
        W(f"\n[5 协同] 球在对方半场{len(oppf)}帧: 压上(x>110)均{statistics.mean(up):.1f}车 ≥2车{sum(x>=2 for x in up)*100//len(oppf)}% | 进攻角色均{statistics.mean(na):.1f}个")

    # 6 车真卡死(位置<3cm/30帧 且非贴球)
    W("\n[6 车真卡死疑点] (>=30帧位移<3cm 且 离球>25cm=非在打球):")
    hit=0
    for c in range(1,6):
        if c==5: continue
        i=0
        while i<n:
            o=car(F[i],c)
            if not o: i+=1; continue
            j=i; x0,y0=o["x"],o["y"]
            while j<n and (lambda oo: oo and math.hypot(oo["x"]-x0,oo["y"]-y0)<3)(car(F[j],c)): j+=1
            if j-i>=30:
                bm=F[(i+j)//2]["ball"]; db=math.hypot(x0-bm["x"],y0-bm["y"]) if bm["vis"] else 999
                if db>25:
                    W(f"  车{c} 帧{F[i]['frame']}-{F[j-1]['frame']}(图f{F[i]['frame']//30:05d}) 卡({x0:.0f},{y0:.0f}) 角色{car(F[(i+j)//2],c)['roleName']} 离球{db:.0f}cm"); hit+=1
                    if hit<=8: digdeep.append((F[i]['frame'],F[j-1]['frame'],f"车{c}真卡死"))
            i=max(j,i+1)
    if hit==0: W("  无(所有静止都在贴球打球)")

    # 回放建议
    W("\n[需回放深挖的帧段] (match_sim_l2b replay <last_session> <champion> <outlog>):")
    if digdeep:
        for a,b,why in digdeep[:10]: W(f"  帧{a}-{b}: {why}")
    else:
        W("  无明显真卡死/无车停滞 → 策略执行基本正常")
    if mrec: W(f"  轨迹: {mrec}")

    open(os.path.join(fdir,"diag_report.txt"),"w",encoding="utf-8").write("\n".join(R)+"\n")
    print("报告写入", os.path.join(fdir,"diag_report.txt"))

if __name__=="__main__":
    if len(sys.argv)<2:
        print(__doc__); sys.exit(1)
    analyze(sys.argv[1], sys.argv[2] if len(sys.argv)>2 else None)
