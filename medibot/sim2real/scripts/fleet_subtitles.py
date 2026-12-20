"""Export editable SRT and render one high-level task caption at a time."""
from fleet_timeline import schedule,out
import subprocess,sys,imageio_ffmpeg,cv2,numpy as np,json
from PIL import Image,ImageDraw,ImageFont
ff=imageio_ffmpeg.get_ffmpeg_exe()
base='Medibot_Four_Wards'
stages=[]
t=0
for n in range(1,5):
    def add(count,caption):
        global t
        stages.append((t,t+count,n,caption))
        t+=count
    if n>1:add(36,'')
    add(702,'抓取药物')
    add(448 if n==1 else len(list(schedule(n,'out'))),f'前往 0{n} 号病房   ×4')
    if n>1:add(36,'')
    add(670,'将药物放到床头柜')
    add(868,'悬挂输液瓶')
    if n<4:
        add(386,'回收提篮')
        add(len(list(schedule(n,'return')))-386-154,'返回药房   ×5')
        add(154,'放回提篮')
def stamp(i):
    ms=round(1000*i/30)
    return f'{ms//3600000:02d}:{ms//60000%60:02d}:{ms//1000%60:02d},{ms%1000:03d}'
subs=[(a,b,s) for a,b,n,s in stages if s]
(out/(base+'.srt')).write_text(''.join(f'{i}\n{stamp(a)} --> {stamp(b)}\n{s}\n\n' for i,(a,b,s) in enumerate(subs,1)),encoding='utf-8-sig')
# A single lower third replaces the baked-in fine-grained activity labels.
font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',40,index=2)
small=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',30,index=2)
def card(n,s):
    im=Image.new('RGBA',(562,94))
    d=ImageDraw.Draw(im)
    d.rounded_rectangle((0,0,561,93),radius=16,fill=(12,26,35,255))
    d.text((68,44),f'0{n} / 04',font=small,fill=(92,222,208),anchor='mm')
    d.line((136,24,136,70),fill=(90,120,131),width=2)
    d.text((349,44),s,font=font,fill='white',anchor='mm')
    return im
if 'test' in sys.argv:
    im=Image.open(out/'ward3_bed_0770_1500.jpg')
    overlay=card(3,'将药物放到床头柜')
    im.paste(overlay,(1344,976),overlay)
    im.crop((1280,900,1920,1080)).save(out/'label_preview.jpg')
    print(t)
    sys.exit()
assert json.loads((out/'fleet_video.json').read_text())['frames']==t
temp=out/(base+'_CN.tmp.mp4')
cmd=[ff,'-v','error','-y','-i',str(out/'fleet_source.mp4'),'-f','rawvideo','-pix_fmt','rgba','-s','562x94','-r','30','-i','pipe:0',
     '-filter_complex','[0:v]crop=1920:990:0:0,pad=1920:1080:0:44:black[clean];[clean][1:v]overlay=x=1344:y=976:shortest=1[v]','-map','[v]','-map_chapters','0','-map_metadata','0',
     '-c:v','libx264','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)]
proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
for a,b,n,s in stages:
    overlay=card(n,s).tobytes() if s else bytes(562*94*4)
    for i in range(a,b):proc.stdin.write(overlay)
    print(b,s,flush=True)
proc.stdin.close()
assert proc.wait()==0
v=cv2.VideoCapture(str(temp))
assert v.get(7)==t and v.get(5)==30
hooks=[]
overview=[]
check={b-8:(n,s) for a,b,n,s in stages if s}
i=0
while v.grab():
    if i in check:
        ok,f=v.retrieve()
        assert ok and f.shape==(1080,1920,3)
        n,s=check[i]
        assert np.mean(np.abs(f[986:1060,1354:1896,::-1].astype(float)-np.array(card(n,s))[10:84,10:552,:3]))<10
        if s=='悬挂输液瓶':hooks.append(f[94:374,18:466])
        if s!='放回提篮' and s!='回收提篮' and not s.startswith('返回'):
            overview.append(cv2.resize(f,(400,225),interpolation=cv2.INTER_AREA))
    i+=1
assert i==t and len(hooks)==4
v.release()
for name,frames,cols in [('overview',overview,4),('release',hooks,2)]:
    cv2.imwrite(str(out/(base+'_'+name+'.jpg')),np.vstack([np.hstack(frames[j:j+cols]) for j in range(0,len(frames),cols)]),[cv2.IMWRITE_JPEG_QUALITY,95])
temp.replace(out/(base+'_CN.mp4'))
print('Verified',t,stamp(t))
