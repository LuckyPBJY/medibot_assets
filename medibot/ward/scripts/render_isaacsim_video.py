"""Render the actual delivered USD in Isaac Sim, following the reviewed camera path."""
import os,json,time,hashlib
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RayTracedLighting','width':1280,'height':800})
import omni.usd
import omni.replicator.core as rep
from pxr import UsdGeom,Gf
R=Path(__file__).resolve().parents[1];OUT=R/'output';D=OUT/'isaacsim_video_frames';D.mkdir(exist_ok=True)
scene_sha=hashlib.sha256((R/'standard_patient_ward.usdc').read_bytes()).hexdigest();path_sha=hashlib.sha256((OUT/'camera_path.json').read_bytes()).hexdigest()
ctx=omni.usd.get_context();ctx.open_stage(str(R/'standard_patient_ward.usdc'))
for _ in range(60):app.update()
while ctx.get_stage_loading_status()[2]>0:app.update()
s=ctx.get_stage();cam=UsdGeom.Camera.Define(s,'/World/InspectionVideoCamera')
cam.CreateHorizontalApertureAttr(36);cam.CreateVerticalApertureAttr(22.5);cam.CreateClippingRangeAttr(Gf.Vec2f(.06,70))
xf=UsdGeom.Xformable(cam);pos=xf.AddTranslateOp();rot=xf.AddOrientOp();lens=cam.CreateFocalLengthAttr()
rp=rep.create.render_product(cam.GetPath().pathString,(1280,800));writer=rep.WriterRegistry.get('BasicWriter');writer.initialize(output_dir=str(D),rgb=True);writer.attach([rp])
path=json.loads((OUT/'camera_path.json').read_text());start=time.time()
for frame in path:
 q=frame['quaternion_wxyz'];pos.Set(Gf.Vec3d(*frame['position']));rot.Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])));lens.Set(frame['lens_mm'])
 rep.orchestrator.step(rt_subframes=4)
 i=frame['frame']
 if i%24==0:
  (OUT/'isaac_video_progress.json').write_text(json.dumps({'frame':i,'total':480,'elapsed_seconds':time.time()-start}))
  print('ISAAC_VIDEO_FRAME',i,flush=True)
rep.orchestrator.wait_until_complete();writer.detach();rp.destroy()
(OUT/'isaac_video_render.json').write_text(json.dumps({'source_usd_sha256':scene_sha,'camera_path_sha256':path_sha,'frames':len(path),'renderer':'Isaac Sim 5.1 / RTX RayTracedLighting','rt_subframes':4,'elapsed_seconds':time.time()-start,'resolution':[1280,800]},indent=2))
print('ISAAC_VIDEO_RENDER_COMPLETE',flush=True);app.close()
