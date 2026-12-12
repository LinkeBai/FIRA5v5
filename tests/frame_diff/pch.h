#pragma once
// 极小桩头 —— 替换旧版工程的 pch.h/stdafx.h(它们只为拉进 MFC/Windows)。
// 旧 DecisionMakingx.cpp / Geometry.cpp 的函数体实测【零】MFC 依赖(无 CString/
// AfxMessageBox/CWnd/... 见 extract.sh 说明), 只在少数【签名/结构体】里用到
// CRect/CPoint/POINT/UINT/BOOL 这几个类型名。这里提供它们的最小定义即可编过。
// 标准库头是补齐 MSVC 原来经 stdafx.h 传递引入的那几个(cstdio/cmath/...)。
#ifndef FRAME_DIFF_PCH_H
#define FRAME_DIFF_PCH_H

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <vector>

typedef int          BOOL;
typedef unsigned int UINT;
#ifndef TRUE
#define TRUE  1
#endif
#ifndef FALSE
#define FALSE 0
#endif
// 旧版大量用到 min/max 宏(MSVC 经 windows.h 提供; g++ 无)
#ifndef min
#define min(a,b) (((a) < (b)) ? (a) : (b))
#endif
#ifndef max
#define max(a,b) (((a) > (b)) ? (a) : (b))
#endif

// Windows 几何类型的最小替身(仅成员访问 .x/.y/.left/.top/.right/.bottom + 构造)
struct POINT  { long x, y; };
struct CPoint { long x, y; CPoint() : x(0), y(0) {} CPoint(long a, long b) : x(a), y(b) {} };
struct CRect  {
    long left, top, right, bottom;
    CRect() : left(0), top(0), right(0), bottom(0) {}
    CRect(int l, int t, int r, int b) : left(l), top(t), right(r), bottom(b) {}
};

#endif // FRAME_DIFF_PCH_H
