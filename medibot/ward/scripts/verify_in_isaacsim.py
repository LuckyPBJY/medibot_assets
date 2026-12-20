"""Open and render the delivered USD using the installed Isaac Sim headless runtime."""
import os,json,time
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RayTracedLighting','width':1280,'height':800})
import omni.usd
import omni.replicator.core as rep
from pxr import Usd,UsdGeom
ROOT=Path(__file__).resolve().parents[1]
ctx=omni.usd.get_context();ctx.open_stage(str(ROOT/'standard_patient_ward.usdc'))
for _ in range(90):app.update()
while ctx.get_stage_loading_status()[2]>0:app.update()
s=ctx.get_stage();meshes=[p for p in s.Traverse() if p.IsA(UsdGeom.Mesh)]
assert len(meshes)>300,len(meshes)
# All inspection cameras have transforms authored in USD; use their actual exported paths.
cameras={p.GetName():str(p.GetPath()) for p in s.Traverse() if p.IsA(UsdGeom.Camera)}
print('ISAAC_CAMERAS',cameras,flush=True)
for name in ['_01_room','_02_patient','_03_supplies','_04_iv','_07_arms']:
 path=cameras.get(name) or next(v for k,v in cameras.items() if name.lstrip('_') in k)
 rp=rep.create.render_product(path,(1280,800));writer=rep.WriterRegistry.get('BasicWriter')
 writer.initialize(output_dir=str(ROOT/'output/isaacsim'/name.lstrip('_')),rgb=True);writer.attach([rp])
 rep.orchestrator.step(rt_subframes=16);rep.orchestrator.wait_until_complete();writer.detach();rp.destroy()
 print('ISAAC_RENDERED',name,flush=True)
report={'runtime':'Isaac Sim','stage_open':True,'mesh_count':len(meshes),'cameras':cameras,'rendered_views':['01_room','02_patient','03_supplies','04_iv','07_arms'],'frames_updated':90,'headless':True}
(ROOT/'output/isaacsim_validation.json').write_text(json.dumps(report,indent=2))
print('ISAAC_VALIDATION_COMPLETE',flush=True);app.close()
