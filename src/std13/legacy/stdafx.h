#pragma once
// 13取7 旧 MFC 决策代码移植桩: 只提供决策代码用到的少量 Win32/MFC 类型, 不引入 MFC
#ifdef UNICODE
#undef UNICODE
#endif
#ifdef _UNICODE
#undef _UNICODE
#endif
#include <windows.h>
#include <cmath>
#include <cstdio>
struct CPoint : POINT { CPoint() { x = y = 0; } CPoint(int a, int b) { x = a; y = b; } };
