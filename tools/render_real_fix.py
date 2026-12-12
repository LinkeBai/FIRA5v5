import csv, math
from pathlib import Path
from PIL import Image, ImageDraw
root=Path(__file__).resolve().parents[1]
folder=root/'std13_runs/real_fix_final/recorded_start_d8_g1.38'
source=max(folder.glob('run_*.csv'),key=lambda p:p.stat().st_mtime)
lines=source.read_text(encoding='utf-8-sig').splitlines()
selected=lines[0].split('points=')[1].split()[0]
rows=list(csv.DictReader(l for l in lines if not l.startswith('#')))
points=list(zip([55,55,55,55,110,110,110,110,110,165,165,165,165],[150,120,60,30,150,120,90,60,30,150,120,60,30]))
def xy(x,y):return (40+float(x)*3,600-float(y)*3)
def render(n):
 im=Image.new('RGB',(760,650),'white');d=ImageDraw.Draw(im)
 d.rectangle((40,60,700,600),outline='black',width=2)
 d.rectangle((*xy(211,94),*xy(219,86)),fill='#555555')
 d.line([xy(220,110),xy(220,70)],fill='green',width=3)
 for i,(x,y) in enumerate(points):
  q=xy(x,y);on=chr(65+i) in selected
  d.ellipse((q[0]-12,q[1]-12,q[0]+12,q[1]+12),fill='#c33' if on else '#ddd')
  d.text((q[0]+13,q[1]-8),chr(65+i),fill='black')
 if n>1:
  d.line([xy(r['x'],r['y']) for r in rows[:n+1]],fill='#2673ce',width=2)
  d.line([xy(r['bx'],r['by']) for r in rows[:n+1]],fill='#f39019',width=3)
 r=rows[n];q=xy(r['x'],r['y']);a=float(r['th'])
 d.ellipse((q[0]-11,q[1]-11,q[0]+11,q[1]+11),fill='#2673ce')
 d.line([q,(q[0]+17*math.cos(a),q[1]-17*math.sin(a))],fill='black',width=3)
 b=xy(r['bx'],r['by']);d.ellipse((b[0]-6,b[1]-6,b[0]+6,b[1]+6),fill='#f39019')
 d.text((40,20),f"Repaired original controller (simulation) | {selected} | t={r['t']} s | completed={int(r['obj'])-1}/7",fill='black')
 d.text((40,620),'Blue: robot   Orange: ball   Gray: fixed goalkeeper   Animation: 6x speed',fill='black')
 return im
render(len(rows)-1).save(folder/'trajectory.png')
frames=[render(i) for i in range(0,len(rows),18)]+[render(len(rows)-1)]
frames[0].save(folder/'simulation.gif',save_all=True,append_images=frames[1:],duration=50,loop=0)
print(folder/'trajectory.png');print(folder/'simulation.gif')
