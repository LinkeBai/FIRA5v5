from pathlib import Path
p=Path('tests/std13_golden/port_test.cpp');s=p.read_text(encoding='utf8').replace('p.clockOverride.fill(dir);r.prepare(p);','p.clockOverride.fill(dir);p.original1425Shot=baseline1425;p.isolatedPositionHistory=!baseline1425;r.prepare(p);');p.write_text(s,encoding='utf8')
import re,json,difflib
root=Path.cwd();out=root/'std13_runs/pd_switch_audit_20261005';out.mkdir(exist_ok=True)
original=(root/'tests/std13_golden/reference/DecisionMakingx.cpp').read_text(encoding='gb18030')
snapshot=(root/'std13_runs/corner_shot_20261004/before_DecisionMakingx.cpp').read_text(encoding='utf-8-sig')
current=(root/'src/std13/legacy/DecisionMakingx.cpp').read_text(encoding='utf8')
def functions(text):
 text=re.sub(r'/\*.*?\*/','',text,flags=re.S);text=re.sub(r'//[^\n]*','',text)
 result={}
 for m in re.finditer(r'(?:int|void|bool|double|BallInformation|CDecisionMakingx::CDecisionMakingx)\s+(?:CDecisionMakingx::)?(\w+)\s*\([^;{}]*\)\s*\{',text):
  a=m.start();i=m.end();depth=1
  while depth and i<len(text):
   if text[i]=='{':depth+=1
   elif text[i]=='}':depth-=1
   i+=1
  result[m.group(1)]=re.sub(r'\s+','',text[a:i])
 return result
orig,old,now=map(functions,[original,snapshot,current]);changed=[n for n in old if n in orig and old[n]!=orig[n]];later=[n for n in now if n in old and now[n]!=old[n]]
print('original to 14:25 functions:',changed);print('14:25 to current functions:',later)
(out/'function_audit.json').write_text(json.dumps({'original_to_1425':changed,'1425_to_development':later},ensure_ascii=False,indent=2),encoding='utf8')
(out/'original_to_1425.diff').write_text(''.join(difflib.unified_diff(original.splitlines(True),snapshot.splitlines(True),fromfile='external-original',tofile='1425-snapshot')),encoding='utf8')
