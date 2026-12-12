"""Decode a frozen external reference; never read production motion sources."""
from pathlib import Path
import hashlib, json, sys, gzip
root=Path(__file__).parent
dst=Path(sys.argv[1]); dst.mkdir(parents=True,exist_ok=True)
golden=gzip.decompress((root/'golden.txt.gz').read_bytes())
assert hashlib.sha256(golden).hexdigest()==json.loads((root/'golden_manifest.json').read_text())['sha256']
(dst/'frozen_golden.txt').write_bytes(golden)
meta=json.loads((root/'reference/provenance.json').read_text(encoding='utf-8'))
for name,digest in meta['sha256'].items():
    data=(root/'reference'/name).read_bytes()
    assert hashlib.sha256(data).hexdigest()==digest, name
    text=data.decode('gb18030').replace('\r\n','\n').replace('\r','')
    if name=='Globe.h': text='#include "stdafx.h"\n'+text
    # Reference motion remains original. Only reset the demonstrated shared PD
    # history bug so one scenario's changed shot cannot contaminate the next one.
    if name=='DecisionMakingx.h':
        text=text.replace('int m_shootSide = 0;','int m_shootSide = 0;\n\tdouble m_positionError = 0;')
    if name=='DecisionMakingx.cpp':
        text=text.replace('static double theta_e2 = 0;\t\t//e2为上一周期角度误差','double& theta_e2 = m_positionError;\t\t//e2为上一周期角度误差')
        text=text.replace('\tm_shootSide = 0;','\tm_shootSide = 0;\n\tm_positionError = 0;')
    (dst/name).write_text(text,encoding='utf-8')
# Independent build-only MFC shims. Method 3 does not use the dialog.
(dst/'pch.h').write_text('#pragma once\n')
(dst/'stdafx.h').write_text('''#pragma once
#include <windows.h>
#include <cmath>
#include <cstdio>
struct CPoint: POINT { CPoint(){x=y=0;} CPoint(int a,int b){x=a;y=b;} };
''')
(dst/'FIRADlg.h').write_text('''#pragma once
#include "stdafx.h"
class CFIRADlg { public:
 bool m_collectdot=false; struct {double x,y;} c_dot[8]{}; int c_i=0;
 POINT c_point{}; struct {struct {double x,y;} groundInfo[1][1];} ground;
 int test_x=0,test_y=0;
};
struct RefApp {void* m_pMainWnd;};
inline RefApp* AfxGetApp(){static CFIRADlg d; static RefApp a{&d};return &a;}
''')
