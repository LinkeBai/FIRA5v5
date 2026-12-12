/// @file usb340_bridge_main.cpp
/// @brief USB340 32位桥接进程 — 让 x64 主程序用上 32 位的 USB340HID61.dll
/// @date 2026-07-08
///
/// 背景：老项目自带的 USB340HID61.dll 是 32 位 (PE32/i386)，x64 进程无法
/// 加载它（这是 Windows 的硬性限制）。而新版主程序因为 OpenCV 5 / Qt6 没有
/// 32 位预编译包，只能按 x64 构建。本程序是标准解法：一个零依赖的 32 位
/// 控制台进程，专门加载 DLL，主程序（USB340BridgeTransmitter）通过匿名
/// 管道向它的 stdin 发文本命令。
///
/// 构建（必须 Win32/x86）：
///   cmake -B build_bridge -S src/hal/win/bridge -A Win32
///   cmake --build build_bridge --config Release
/// 产物 usb340_bridge.exe 放到主程序 exe 同目录（连同 USB340HID61.dll）。
///
/// 用法：usb340_bridge.exe [dll路径=USB340HID61.dll] [初始频率=418]
///
/// stdin 文本协议（一行一条命令）：
///   S l1 r1 l2 r2 l3 r3 l4 r4 l5 r5   发送5辆车轮速（高频命令，无回执）
///   F <freq>                          设置频率 402-527，回执 OK/ERR
///   G                                 查询频率，回执数字/ERR
///   C                                 查询设备是否在场，回执 1/0（? 表示无法检测）
///   X                                 全部停车，回执 OK
///   Q                                 退出，回执 OK
/// 启动成功输出一行 READY，失败输出 ERR <原因> 并以非零码退出。
///
/// DLL 调用序列逐行对应老版本 FIRADlg.cpp：
///   InitUSB340()+SetFre(fre,0)        line 366-368
///   BuildCarSpeed(1..5)+SendAll(11)   line 3942-3948

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// USB340HID61_DEF.h 的函数签名（BYTE=unsigned char，默认 __cdecl）
using FnInitUSB340    = bool (*)();
using FnCheckIfExist  = bool (*)();
using FnGetFre        = int  (*)();
using FnSetFre        = bool (*)(int fre, bool op);
using FnBuildCarSpeed = bool (*)(unsigned char carNum, int left, int right);
using FnSendAll       = bool (*)(int num);

int main(int argc, char** argv) {
    // 无缓冲保证每条回执立即可被主程序读到（Windows CRT 不支持真正的
    // 行缓冲，_IOLBF 会被当作全缓冲处理，管道场景必须用 _IONBF）
    setvbuf(stdout, nullptr, _IONBF, 0);

    const char* dllPath = (argc > 1) ? argv[1] : "USB340HID61.dll";
    int frequency = (argc > 2) ? atoi(argv[2]) : 418;  // 老版本默认 418=蓝方

    HMODULE dll = LoadLibraryA(dllPath);
    if (dll == nullptr) {
        printf("ERR LoadLibrary(%s) failed, code=%lu\n", dllPath, GetLastError());
        return 1;
    }

    // DLL 用 C++ 编译且头文件没加 extern "C"，导出的是 MSVC 修饰名
    // （dumpbin /exports 实测）。先按修饰名找，找不到回落纯名（兼容
    // 将来可能出现的 extern "C" 版本）。
    auto findFn = [dll](const char* decorated, const char* plain) -> FARPROC {
        FARPROC p = GetProcAddress(dll, decorated);
        return p != nullptr ? p : GetProcAddress(dll, plain);
    };
    auto fnInit    = reinterpret_cast<FnInitUSB340>(findFn("?InitUSB340@@YA_NXZ", "InitUSB340"));
    auto fnCheck   = reinterpret_cast<FnCheckIfExist>(findFn("?CheckIfExist@@YA_NXZ", "CheckIfExist"));
    auto fnGetFre  = reinterpret_cast<FnGetFre>(findFn("?GetFre@@YAHXZ", "GetFre"));
    auto fnSetFre  = reinterpret_cast<FnSetFre>(findFn("?SetFre@@YA_NH_N@Z", "SetFre"));
    auto fnBuild   = reinterpret_cast<FnBuildCarSpeed>(findFn("?BuildCarSpeed@@YA_NEHH@Z", "BuildCarSpeed"));
    auto fnSendAll = reinterpret_cast<FnSendAll>(findFn("?SendAll@@YA_NH@Z", "SendAll"));
    if (!fnInit || !fnBuild || !fnSendAll) {
        printf("ERR GetProcAddress failed (wrong DLL?)\n");
        return 1;
    }

    printf("LOADED\n");  // DLL 加载成功的中间状态，便于诊断崩溃位置

    // 原 OnInitDialog() line 366-368
    if (!fnInit()) {
        printf("ERR InitUSB340 failed (transmitter not plugged in?)\n");
        return 1;
    }
    // InitUSB340 只初始化 HID 接口，没插发射器也可能返回 true。
    // 用 DLL 自带的 CheckIfExist 真正确认设备在场——它能解析到（能确定
    // 设备语义）时，返回 false 就直接判定没连上。解析不到则跳过此检查，
    // 退回旧的宽松行为，避免因导出名不符而误杀正常设备。
    if (fnCheck && !fnCheck()) {
        printf("ERR device not detected (CheckIfExist=false)\n");
        return 1;
    }
    if (fnSetFre) fnSetFre(frequency, false);

    printf("READY\n");

    FILE* txLog = fopen("usb340_tx_diagnostic.log", "a");
    if (txLog) { fprintf(txLog, "SESSION pid=%lu frequency=%d\n", GetCurrentProcessId(), frequency); fflush(txLog); }
    ULONGLONG lastTxLog = 0;
    char lineBuf[256];
    while (fgets(lineBuf, sizeof(lineBuf), stdin) != nullptr) {
        // 剥离 UTF-8 BOM（PowerShell 管道测试时会在首行注入 EF BB BF）
        char* line = lineBuf;
        if (static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB &&
            static_cast<unsigned char>(line[2]) == 0xBF) {
            line += 3;
        }
        switch (line[0]) {
        case 'S': {  // 高频命令，不回执（避免主程序不读回执时管道堵塞）
            int v[10] = {0};
            if (sscanf(line + 1, "%d %d %d %d %d %d %d %d %d %d",
                       &v[0], &v[1], &v[2], &v[3], &v[4],
                       &v[5], &v[6], &v[7], &v[8], &v[9]) == 10) {
                bool built = true;
                for (int i = 0; i < 5; ++i) {
                    built = fnBuild(static_cast<unsigned char>(i + 1), v[i * 2], v[i * 2 + 1]) && built;
                }
                bool sent = fnSendAll(11);
                ULONGLONG now = GetTickCount64();
                if (txLog && now - lastTxLog >= 1000) {
                    fprintf(txLog, "tick=%llu frequency=%d build=%d send=%d wheels=%d,%d;%d,%d;%d,%d;%d,%d;%d,%d\n",
                        now, frequency, int(built), int(sent), v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9]);
                    fflush(txLog); lastTxLog = now;
                }
            }
            break;
        }
        case 'F': {
            int f = 0;
            if (sscanf(line + 1, "%d", &f) == 1 && fnSetFre) {
                frequency = f;
                printf(fnSetFre(f, false) ? "OK\n" : "ERR SetFre failed\n");
            } else {
                printf("ERR bad F command\n");
            }
            break;
        }
        case 'D': {  // Zero-speed diagnostic: never energizes a motor.
            bool built = true;
            for (int i = 1; i <= 5; ++i)
                built = fnBuild(static_cast<unsigned char>(i), 0, 0) && built;
            bool sent = fnSendAll(11);
            printf("DIAG device=%d frequency=%d build=%d send=%d\n",
                fnCheck ? int(fnCheck()) : -1, fnGetFre ? fnGetFre() : frequency,
                int(built), int(sent));
            break;
        }
        case 'G':
            if (fnGetFre) printf("%d\n", fnGetFre());
            else          printf("%d\n", frequency);
            break;
        case 'C':  // 实时查询设备是否在场，回执 1/0（解析不到则回 ?）
            if (fnCheck) printf("%d\n", fnCheck() ? 1 : 0);
            else         printf("?\n");
            break;
        case 'X':
            // CarNum=0 = 全部车装载相同速度（DLL 文档语义）
            fnBuild(0, 0, 0);
            fnSendAll(11);
            printf("OK\n");
            break;
        case 'B': {  // 诊断用：CarNum=0 广播，绕开车号寻址，确认车号是否配置正确
            int l = 0, r = 0;
            if (sscanf(line + 1, "%d %d", &l, &r) == 2) {
                fnBuild(0, l, r);
                fnSendAll(11);
                printf("OK\n");
            } else {
                printf("ERR bad B command\n");
            }
            break;
        }
        case 'Q':
            printf("OK\n");
            return 0;
        default:
            break;  // 空行/未知命令忽略
        }
    }
    // stdin 关闭 = 主程序退出/崩溃/被强杀。RF 板会自主循环广播最后装载的
    // 一帧, 不压零就退出 = 车带旧指令永动(2026-07-21 真机实锤: "结束比赛后
    // 小车还在收指令")。退出前全车装零速并广播, 双保险发两遍。
    if (fnBuild && fnSendAll) {
        fnBuild(0, 0, 0);
        fnSendAll(11);
        fnBuild(0, 0, 0);
        fnSendAll(11);
    }
    return 0;
}
