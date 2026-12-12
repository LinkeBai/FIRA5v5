from pathlib import Path
p=Path('src/std13/legacy/Baseline1442Shots.inc');s=p.read_text(encoding='utf8').replace(' || centreRayGoal<71 || centreRayGoal>109','');p.write_text(s,encoding='utf8')
p=Path('tools/std13_replay_audit.cpp');s=p.read_text(encoding='utf8').replace('feature!="smooth")','feature!="smooth"&&feature!="fixes")').replace('current.prepare(p);','if(feature=="fixes")p.controlFixes=true;\n    current.prepare(p);');p.write_text(s,encoding='utf8')
