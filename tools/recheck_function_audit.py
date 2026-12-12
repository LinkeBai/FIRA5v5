from pathlib import Path
import re,json
root=Path.cwd();ref=root/'tests/std13_golden/reference/DecisionMakingx.cpp';old=root/'std13_runs/corner_shot_20261004/before_DecisionMakingx.cpp';new=root/'src/std13/legacy/DecisionMakingx.cpp'
def funcs(text):
 text=re.sub(r'/\*.*?\*/','',text,flags=re.S);text=re.sub(r'//[^\n]*','',text);out={}
 for m in re.finditer(r'CDecisionMakingx::(\w+)\s*\([^{};]*\)\s*\{',text):
  i=m.end();d=1
  while d and i<len(text):
   if text[i]=='{':d+=1
   if text[i]=='}':d-=1
   i+=1
  out[m.group(1)]=re.sub(r'\s+','',text[m.start():i])
 return out
x,y,z=funcs(ref.read_text(encoding='gb18030')),funcs(old.read_text(encoding='utf-8-sig')),funcs(new.read_text(encoding='utf8'))
r={'original_to_1425':[k for k in y if k in x and y[k]!=x[k]],'1425_to_development':[k for k in z if k in y and y[k]!=z[k]]};print(json.dumps(r,ensure_ascii=False,indent=2));(root/'std13_runs/pd_switch_audit_20261005/function_audit.json').write_text(json.dumps(r,indent=2),encoding='utf8')
