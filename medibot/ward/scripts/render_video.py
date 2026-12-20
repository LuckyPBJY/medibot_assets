"""Render a resumable 20-second, 24-fps inspection tour from the final .blend."""
import bpy,sys,time,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'output';F=OUT/'frames';F.mkdir(exist_ok=True)
prefs=bpy.context.preferences.addons['cycles'].preferences
prefs.compute_device_type='OPTIX';prefs.get_devices()
for d in prefs.devices:d.use=d.type=='OPTIX'
s=bpy.context.scene;s.cycles.device='GPU';s.camera=bpy.data.objects['Ward_walkthrough']
s.render.resolution_x=1280;s.render.resolution_y=800;s.render.resolution_percentage=100
s.cycles.samples=20;s.cycles.use_denoising=True;s.render.image_settings.file_format='PNG'
# Cache static scene data on the GPU between frames.
s.render.use_persistent_data=True
if '--inspect' in sys.argv:
 frames=[1,55,90,130,170,200,235,260,285,320,365,390,420,450,480]
else:frames=range(1,481)
for f in frames:
 p=F/f'{f:04d}.png'
 if p.is_file() and p.stat().st_size>50000:continue
 s.frame_set(f);s.render.filepath=str(p);bpy.ops.render.render(write_still=True)
 (OUT/'render_progress.json').write_text(json.dumps({'frame':f,'total':480,'time':time.time()}))
 print('VIDEO_FRAME',f,flush=True)
print('VIDEO_RENDER_COMPLETE',flush=True)
