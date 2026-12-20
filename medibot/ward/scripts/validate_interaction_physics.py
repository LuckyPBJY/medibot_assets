"""Run real PhysX settling and scene-query checks on the interaction-ready ward."""
import os,json,hashlib,time
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RayTracedLighting'})
import numpy as np,carb,omni.usd
from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Gf
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import RigidPrim
from omni.physx import get_physx_scene_query_interface
R=Path(__file__).resolve().parents[1];O=R/'output';P=R/'standard_patient_ward.usdc';before_hash=hashlib.sha256(P.read_bytes()).hexdigest()
manifest=json.loads((O/'interaction_physics_manifest.json').read_text());paths=[b['path'] for b in manifest['bodies']]
ctx=omni.usd.get_context();ctx.open_stage(str(P))
for _ in range(30):app.update()
s=ctx.get_stage()
sim=SimulationContext(physics_dt=1/240,rendering_dt=1/60,stage_units_in_meters=1,physics_prim_path='/World/PhysicsScene',backend='numpy',device='cpu')
view=RigidPrim(paths,name='medicines_validation',reset_xform_properties=False,disable_stablization=False)
sim.initialize_physics();sim.play();view.initialize()
p0,q0=view.get_world_poses();p0=np.array(p0);q0=np.array(q0)
start=time.time()
for step in range(2400):
 sim.step(render=False)
 if step%480==0:print('PHYSICS_SETTLE_STEP',step,flush=True)
p1,q1=view.get_world_poses();p1=np.array(p1);q1=np.array(q1);vel=np.array(view.get_linear_velocities());ang=np.array(view.get_angular_velocities())
drift=np.linalg.norm(p1-p0,axis=1);tilt=2*np.arccos(np.clip(np.abs(np.sum(q0*q1,axis=1)),0,1))
print('RIGID_VIEW_KINEMATIC_API',[n for n in dir(view._physics_view) if 'kinematic' in n.lower()],flush=True)
query=get_physx_scene_query_interface();print('QUERY_METHODS',[n for n in dir(query) if 'overlap' in n],flush=True)
def sphere(center,radius):
 hits=[]
 def cb(hit):hits.append({'collider':str(getattr(hit,'collision','')),'body':str(getattr(hit,'rigid_body',''))});return True
 query.overlap_sphere(radius,carb.Float3(*center),cb,False);return hits
queries=[]
for name,pos,radius,expected in [
 ('cabinet_interior_is_hollow',(2.05,-3.02,.82),.005,False),
 ('closed_cabinet_glass_blocks',(2.05,-2.745,.80),.004,True),
 ('fixed_drawer_front_blocks',(.10,2.222,.365),.003,True),
 ('IV_pole_blocks',(.05,1.94,.40),.004,True),
 ('open_hook_mouth_is_free',(.25,1.94,.963),.003,False),
 ('hook_wire_blocks',(.25,1.94,.925),.003,True),
 ('rack_access_above_stock_is_free',(-.6,-2.82,.85),.005,False)]:
 hits=sphere(pos,radius);queries.append({'name':name,'expected_collision':expected,'collision':bool(hits),'hits':hits,'passed':bool(hits)==expected})
report={'source_usd_sha256':before_hash,'physics_seconds':10,'steps':2400,'physics_hz':240,'dynamic_objects':len(paths),'elapsed_wall_seconds':time.time()-start,'max_position_drift_m':float(drift.max()),'max_final_linear_speed_m_s':float(np.linalg.norm(vel,axis=1).max()),'max_final_angular_speed_rad_s':float(np.linalg.norm(ang,axis=1).max()),'max_orientation_change_rad':float(tilt.max()),'scene_queries':queries,'object_results':[{'path':str(path),'position_drift_m':float(d),'final_position_m':list(map(float,pos))} for path,d,pos in zip(view.prim_paths,drift,p1)]}
fail=[]
if len(paths)!=126:fail.append('dynamic body count')
if not np.isfinite(p1).all():fail.append('nonfinite pose')
if drift.max()>.005:fail.append('medicines drift or fall from support')
if np.linalg.norm(vel,axis=1).max()>.01:fail.append('medicines do not settle')
if any(not q['passed'] for q in queries):fail.append('scene query mismatch')
# Reversible contact test: release one carton and bottle 8 cm above the empty bedside top.
# Test poses live only in memory; the delivered cabinet remains empty.
probe_paths=['/World/Medicine_carton_L0_0','/World/Oral_bottle_0_body']
probe=RigidPrim(probe_paths,name='drop_contact_validation',reset_xform_properties=False,disable_stablization=False);probe.initialize()
pp,qq=probe.get_world_poses();pp=np.array(pp);bottom_offsets=[]
for j,path in enumerate(probe.prim_paths):
 offset=.050 if 'carton' in path else .03705
 bottom_offsets.append(offset);pp[j]=[-.03 if 'carton' in path else .22,2.46,.48+.08+offset]
probe.set_world_poses(positions=pp);probe.set_linear_velocities(np.zeros((2,3),dtype=np.float32));probe.set_angular_velocities(np.zeros((2,3),dtype=np.float32))
for _ in range(720):sim.step(render=False)
landed,_=probe.get_world_poses();landed=np.array(landed);drop_results=[]
for path,pos,offset in zip(probe.prim_paths,landed,bottom_offsets):
 error=abs(float(pos[2])-offset-.48);passed=error<.002
 drop_results.append({'path':path,'support':'RightBedsideCabinet_top','bottom_height_m':float(pos[2])-offset,'expected_height_m':.48,'passed':passed})
 if not passed:fail.append('drop contact test failed: '+path)
report['drop_contact_tests']=drop_results
report['failures']=fail;(O/'interaction_physics_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='object_results'},indent=2),flush=True)
sim.stop();app.close();assert hashlib.sha256(P.read_bytes()).hexdigest()==before_hash;assert not fail,fail
