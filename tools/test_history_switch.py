from pathlib import Path
p=Path('tests/std13_golden/corner_test.cpp');s=p.read_text(encoding='utf8');at=s.index('int main()try{')+len('int main()try{');s=s[:at]+'''
 {Probe a,b;dbROBOTPOSTURE r{};dbLRWheelVelocity w{};
  a.m_isolatedPositionHistory=false;b.m_isolatedPositionHistory=false;
  a.ToPositionPD(&r,{10,3},70,20,&w);
  const double previous=a.m_audit.at("pd_error");
  b.Initialize();b.ToPositionPD(&r,{10,2},70,20,&w);
  check(fabs(b.m_audit.at("pd_previous_error")-previous)<1e-12,"legacy history cleared across runs");
  b.m_isolatedPositionHistory=true;b.Initialize();b.ToPositionPD(&r,{10,2},70,20,&w);
  check(b.m_audit.at("pd_previous_error")==0,"isolated history did not start at zero");
 }
'''+s[at:];p.write_text(s,encoding='utf8')
