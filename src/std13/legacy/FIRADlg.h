#pragma once
// 13取7 旧 MFC 决策代码移植桩: 方法一的"取点"会访问主对话框, 方法三不用; 桩对象 m_collectdot 恒 false
#include "stdafx.h"
struct Std13StubGround { struct { double x, y; } groundInfo[1][1]; };
class CFIRADlg {
public:
    bool m_collectdot = false;
    struct { double x, y; } c_dot[8] = {};
    int c_i = 0;
    POINT c_point{};
    Std13StubGround ground{};
    int test_x = 0, test_y = 0;
};
struct Std13StubApp { void* m_pMainWnd; };
inline Std13StubApp* AfxGetApp() { static CFIRADlg d; static Std13StubApp a{&d}; return &a; }
