"""Remove baked-in task labels by framing the clean image above the caption strip."""
from fleet_timeline import out
import imageio_ffmpeg, subprocess, cv2, json
temp=out/'Medibot_Four_Wards_clean.tmp.mp4'
subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-y','-i',str(out/'fleet_source.mp4'),
                '-vf','crop=1920:990:0:0,pad=1920:1080:0:44:black','-map','0:v','-map_metadata','-1','-map_chapters','-1',
                '-c:v','libx264','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)],check=True)
expected=json.loads((out/'fleet_video.json').read_text())['frames']
v=cv2.VideoCapture(str(temp))
assert v.get(7)==expected and v.get(5)==30
i=0
while v.grab():
    if i%300==0:
        ok,f=v.retrieve()
        assert ok and f.shape==(1080,1920,3)
        assert f[1040:,:].mean()<2 and f[:36,:].mean()<2
    i+=1
assert i==expected
v.release()
temp.replace(out/'Medibot_Four_Wards_clean.mp4')
print('Verified clean',i)
