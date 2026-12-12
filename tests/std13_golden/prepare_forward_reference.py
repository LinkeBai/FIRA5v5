"""Independent original oracle plus the explicit reviewed forward-motion changes.
The original frozen reference and its golden file are retained unchanged.
"""
from pathlib import Path
import sys,json,shutil
root=Path(__file__).parent
src=Path(sys.argv[1]);dst=Path(sys.argv[2]);dst.mkdir(parents=True,exist_ok=True)
for p in src.iterdir():
 if p.is_file() and p.suffix.lower() in ['.h','.cpp']:shutil.copy2(p,dst/p.name)
p=dst/'DecisionMakingx.cpp';text=p.read_text(encoding='utf-8')
for change in json.loads((root/'forward_motion_patch.json').read_text(encoding='utf-8')):
 start=text.index(change['scope']) if 'scope' in change else 0
 assert text[start:].count(change['before'])==1, 'reviewed patch no longer applies'
 text=text[:start]+text[start:].replace(change['before'],change['after'])
p.write_text(text,encoding='utf-8')
