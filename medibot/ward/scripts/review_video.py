"""Inspect the encoded artifact, detect black frames, and save a review contact sheet."""
from pathlib import Path
import imageio.v2 as imageio,numpy as np,json
from PIL import Image,ImageDraw
R=Path(__file__).resolve().parents[1];O=R/'output';P=O/'ward_walkthrough.mp4';reader=imageio.get_reader(P)
select=[0,23,47,71,95,119,143,167,191,215,239,263,287,311,335,359,383,407,443,479]
sheet=Image.new('RGB',(1600,880),'#18242a');draw=ImageDraw.Draw(sheet)
stats=[];saved=[]
for i,frame in enumerate(reader):
 small=np.asarray(Image.fromarray(frame).resize((160,100)),dtype=np.float32);mean=float(small.mean());black=float((small.mean(axis=2)<8).mean())
 stats.append({'frame':i+1,'mean_rgb':mean,'near_black_fraction':black})
 if i in select:
  im=Image.fromarray(frame);im.thumbnail((320,200));j=select.index(i);x=j%5*320;y=j//5*220;sheet.paste(im,(x,y));draw.text((x+7,y+203),f'{i/24:05.2f}s  frame {i+1}',fill='white');saved.append(i+1)
  if i==0:Image.fromarray(frame).save(O/'video_poster.png')
reader.close();sheet.save(O/'final_video_contactsheet.jpg',quality=94)
report={'decoded_frames':len(stats),'sampled_frames':saved,'minimum_frame_mean_rgb':min(x['mean_rgb'] for x in stats),'maximum_near_black_fraction':max(x['near_black_fraction'] for x in stats),'black_frames':[x['frame'] for x in stats if x['mean_rgb']<15 or x['near_black_fraction']>.65],'contact_sheet':'final_video_contactsheet.jpg'}
(O/'video_visual_metrics.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));assert len(stats)==480 and not report['black_frames']
