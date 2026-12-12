exec(open('tools/analyze_latest_audit.py',encoding='utf-8-sig').read().split('sp=[]')[0])
from PIL import Image,ImageDraw
chosen=[]
for target in [1.9,2.0,2.1,4.2,6.8,10.0,16.7,17.0,17.3]:
 z=min([z for z in v if 'image' in z],key=lambda z:abs((z['capture_utc_ms']-v[0]['capture_utc_ms'])/1000-target));chosen.append(z)
 print(round((z['capture_utc_ms']-v[0]['capture_utc_ms'])/1000,3),z['robots'],c.get(z['vision_monotonic_s'],{}).get('wheels',[{}]*2)[1])
canvas=Image.new('RGB',(900,300),'white');canvas=Image.new('RGB',(900,300*((len(chosen)+2)//3)),'white');draw=ImageDraw.Draw(canvas)
for i,z in enumerate(chosen):
 im=Image.open(p/z['image']);r=z['robots'][0];px,py=r['px'],r['py'];d=ImageDraw.Draw(im);d.ellipse((px-5,py-5,px+5,py+5),outline='lime',width=2);im=im.crop((int(px)-100,int(py)-100,int(px)+100,int(py)+100));im=im.resize((270,270));x=i%3*300;y=i//3*300;canvas.paste(im,(x,y+25));draw.text((x,y+5),f't={(z["capture_utc_ms"]-v[0]["capture_utc_ms"])/1000:.3f} frame{z["frame"]}',fill='black')
canvas.save(out/'robot_crops.jpg')
