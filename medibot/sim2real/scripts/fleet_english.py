"""Create the English edition from the shared master and Chinese cue times."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import cv2, imageio_ffmpeg, numpy as np, subprocess, re
out=Path(__file__).resolve().parents[2]/'analysis/delivery'
base='Medibot_Four_Wards_EN'
ff=imageio_ffmpeg.get_ffmpeg_exe()
labels=['Picking up medication','Heading to Ward {:02d}   4×','Placing medication at the bedside',
        'Hanging the IV bottle','Retrieving the basket','Returning to the pharmacy   5×','Setting down the basket']
blocks=(out/'Medibot_Four_Wards.srt').read_text(encoding='utf-8-sig').strip().split('\n\n')
assert len(blocks)==25
def frame(ts):
    h,m,s,ms=map(int,re.split('[:,]',ts))
    return round(30*(3600*h+60*m+s+ms/1000))
cues=[]
srt=[]
for i,block in enumerate(blocks):
    num,times,_=block.splitlines()
    n=i//7+1
    label=labels[i%7].format(n)
    a,b=map(frame,times.split(' --> '))
    cues.append((a,b,n,label))
    srt.append(f'{num}\n{times}\n{label}\n')
(out/(base+'.srt')).write_text('\n'.join(srt),encoding='utf-8-sig')
meta=out/(base+'.ffmetadata')
meta.write_text(';FFMETADATA1\ntitle=Medibot | Four-Ward Delivery Simulation\ncomment=Simulated routes with shared loading and bedside manipulation replays.\n'+''.join(
    f'[CHAPTER]\nTIMEBASE=1/30\nSTART={a}\nEND={b}\ntitle=Ward {n:02d} - {s}\n' for a,b,n,s in cues))
def font(size):
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',size)
bg=(12,26,35,255)
header=Image.new('RGBA',(452,32),bg)
panel=Image.new('RGBA',(452,678))
for j,s in enumerate(['D435i   HEAD','D405   LEFT WRIST','D405   RIGHT WRIST']):
    h=header.copy()
    ImageDraw.Draw(h).text((11,16),s,font=font(19),anchor='lm',fill='white')
    panel.paste(h,(0,j*323))
panel.save(out/'fleet_camera_en.png')
def task(n,s):
    im=Image.new('RGBA',(772,94))
    if s:
        d=ImageDraw.Draw(im)
        d.rounded_rectangle((0,0,771,93),radius=16,fill=bg)
        d.text((70,46),f'{n:02d} / 04',font=font(26),fill=(92,222,208),anchor='mm')
        d.line((140,24,140,70),fill=(90,120,131),width=2)
        assert font(31).getlength(s)<608
        d.text((456,46),s,font=font(31),fill='white',anchor='mm')
    return im
tmp=out/(base+'.tmp.mp4')
cmd=[ff,'-v','error','-y','-i',str(out/'fleet_source.mp4'),'-i',str(out/'fleet_camera_en.png'),
     '-f','ffmetadata','-i',str(meta),'-f','rawvideo','-pix_fmt','rgba','-s','772x94','-r','30','-i','pipe:0',
     '-filter_complex','[0:v]crop=1920:990:0:0,pad=1920:1080:0:44:black[a];[a][1:v]overlay=16:62[b];[b][3:v]overlay=1134:976:shortest=1[v]',
     '-map','[v]','-map_chapters','2','-map_metadata','2','-c:v','libx264','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(tmp)]
with subprocess.Popen(cmd,stdin=subprocess.PIPE) as p:
    last=0
    for a,b,n,s in cues:
        card=task(n,s).tobytes()
        for i in range(last,a):p.stdin.write(bytes(len(card)))
        for i in range(a,b):p.stdin.write(card)
        last=b
        print(b,s,flush=True)
    p.stdin.close()
    assert p.wait()==0
v=cv2.VideoCapture(str(tmp))
assert v.get(7)==last==13491 and v.get(5)==30
checks={b-8:(n,s) for a,b,n,s in cues}
i=0
while v.grab():
    if i in checks:
        ok,f=v.retrieve()
        assert ok and f.shape==(1080,1920,3)
        n,s=checks[i]
        assert np.abs(f[986:1060,1144:1896,::-1].astype(float)-np.array(task(n,s))[10:84,10:762,:3]).mean()<10
        for j in range(3):
            y=62+j*323
            assert np.abs(f[y:y+32,16:468,::-1].astype(float)-np.array(panel)[323*j:323*j+32,:,:3]).mean()<10
        if s==labels[2] and n==4:cv2.imwrite(str(out/(base+'.jpg')),f)
    i+=1
assert i==last
v.release()
tmp.replace(out/(base+'.mp4'))
print('Verified',i)
