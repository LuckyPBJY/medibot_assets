"""Assemble the four deliveries without re-encoding. Chapters use frame time."""
from fleet_cuts import prepare
from fleet_timeline import schedule,out
import cv2, imageio_ffmpeg, json, numpy as np, subprocess
from pathlib import Path

parts=[]
markers=[]
samples=[]
total=0
def add(name,count):
    global total
    video=cv2.VideoCapture(str(out/(name+'.mp4')))
    assert (video.get(3),video.get(4),video.get(5),video.get(7))==(1920,1080,30,count),name
    video.release()
    parts.append(f"file '{name}.mp4'")
    total+=count

def mark(n,label):
    markers.append((total,f'{n:02d} 号病房 · {label}'))

for n in range(1,5):
    mark(n,'抓取药物')
    if n>1:add(prepare(n,'pharmacy',f'ward{n-1}_return_0000'),36)
    samples.append(total+180)
    add('01_pharmacy',702)
    mark(n,'前往病房')
    samples.append(total+135)
    if n==1:
        add('02_forward',448)
    else:
        add(f'ward{n}_out_0000',len(list(schedule(n,'out'))))
    mark(n,'放置药物')
    if n>1:add(prepare(n,'bed',f'ward{n}_out_0000'),36)
    samples.extend([total+400,total+655,total+1375,total+1536])
    markers.append((total+670,f'{n:02d} 号病房 · 悬挂输液瓶'))
    if n==1:
        add('03_actions',1440)
        add('03_release',98)
    else:
        add(f'ward{n}_bed_0000',770)
        add(f'ward{n}_bed_0770',768)
    if n<4:
        mark(n,'返回药房')
        add(f'ward{n}_return_0000',len(list(schedule(n,'return'))))

manifest=out/'fleet_clips.txt'
manifest.write_text('\n'.join(parts)+'\n')
metadata=out/'fleet.ffmetadata'
metadata.write_text(';FFMETADATA1\ntitle=Medibot 四病房配送仿真\ncomment=分段物理仿真回放，四条独立去程，共用装篮及床旁操作轨迹。\n'+
    ''.join(f'[CHAPTER]\nTIMEBASE=1/30\nSTART={start}\nEND={end}\ntitle={title}\n'
            for (start,title),(end,_) in zip(markers,markers[1:]+[(total,'')])))
target=out/'fleet_source.mp4'
temp=target.with_suffix('.tmp.mp4')
subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-y','-f','concat','-i',str(manifest),
                '-f','ffmetadata','-i',str(metadata),'-map','0:v','-map_metadata','1','-map_chapters','1',
                '-c','copy','-movflags','+faststart',str(temp)],check=True)
video=cv2.VideoCapture(str(temp))
assert video.get(5)==30 and video.get(7)==total
review=[]
heads=[]
count=0
while video.grab():
    if count in samples:
        ok,frame=video.retrieve()
        assert ok and frame.shape==(1080,1920,3)
        for region in [frame[50:330,18:466],frame[373:653,18:466],frame[696:976,18:466],frame[:,468:]]:
            assert region.std()>5
        review.append(cv2.resize(frame,(320,180),interpolation=cv2.INTER_AREA))
        if len(review)%6 in (5,0):heads.append(frame[50:330,18:466])
    count+=1
video.release()
assert count==total and len(review)==24
for name,frames,cols in [('Four_Wards_review',review,6),('Four_Wards_hooks',heads,2)]:
    cv2.imwrite(str(out/(name+'.jpg')),np.vstack([np.hstack(frames[i:i+cols]) for i in range(0,len(frames),cols)]),[cv2.IMWRITE_JPEG_QUALITY,95])
data=dict(frames=total,duration_s=total/30,bytes=temp.stat().st_size,chapters=[(round(t/30,2),label) for t,label in markers])
print(data)
(out/'fleet_video.json').write_text(json.dumps(data,ensure_ascii=False,indent=2))
temp.replace(target)
