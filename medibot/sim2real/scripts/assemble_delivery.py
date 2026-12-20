"""Concatenate the rendered sections and check all output frames."""
import json,subprocess
from pathlib import Path
import cv2,imageio_ffmpeg,numpy as np
out=Path(__file__).resolve().parents[2]/'analysis/delivery'
clips=['01_pharmacy','02_forward','03_actions','03_release']
expected=[702,448,1440,98]
manifest=out/'delivery_01.txt'
manifest.write_text(''.join(f"file '{name}.mp4'\n" for name in clips))
target=out/'Medibot_Ward01.mp4'
subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-y','-f','concat','-i',str(manifest),'-c','copy','-movflags','+faststart',str(target)],check=True)
c=cv2.VideoCapture(str(target))
assert c.get(5)==30 and c.get(7)==sum(expected)
frames=[]
times=[0,3.6,6.9,12.8,16.8,21.5,27.2,35,38.2,42,48,51.2,55,58,65,71,75,81,84,85.5,86.5,87,88.5,89.5]
for i in range(sum(expected)):
    ok,a=c.read()
    assert ok and a.shape==(1080,1920,3)
    if i in [round(t*30) for t in times]:
        frames.append(cv2.resize(a,(384,216),interpolation=cv2.INTER_AREA))
c.release()
cv2.imwrite(str(out/'review01.jpg'),np.vstack([np.hstack(frames[i:i+4]) for i in range(0,len(frames),4)]))
print(target,target.stat().st_size,sum(expected)/30)
