"""Encode and decode-check the entire saved 20 s video, not just its file header."""
from pathlib import Path
import imageio.v2 as imageio
import imageio_ffmpeg,subprocess,json,hashlib,sys
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'output'
cycles='--cycles' in sys.argv
F=OUT/('frames' if cycles else 'isaacsim_video_frames');P=OUT/('ward_walkthrough_cycles.mp4' if cycles else 'ward_walkthrough.mp4')
start=1 if cycles else 0;pattern='%04d.png' if cycles else 'rgb_%04d.png'
files=[F/(f'{i:04d}.png' if cycles else f'rgb_{i:04d}.png') for i in range(start,start+480)]
assert all(p.is_file() for p in files),'Missing rendered frames'
ff=imageio_ffmpeg.get_ffmpeg_exe()
subprocess.run([ff,'-y','-framerate','24','-start_number',str(start),'-i',str(F/pattern),'-frames:v','480','-c:v','libx264','-preset','slow','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(P)],check=True)
r=imageio.get_reader(P);meta=r.get_meta_data();n=0
for frame in r:
 assert frame.shape[:2]==(800,1280);n+=1
r.close();assert n==480,n
report={'video':str(P),'decoded_frames':n,'fps':meta['fps'],'duration_seconds':n/meta['fps'],'size':meta['size'],'renderer':'Blender Cycles' if cycles else 'Isaac Sim RTX RayTracedLighting','codec':meta.get('codec'),'bytes':P.stat().st_size,'sha256':hashlib.sha256(P.read_bytes()).hexdigest()}
(OUT/('cycles_video_validation.json' if cycles else 'video_validation.json')).write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
