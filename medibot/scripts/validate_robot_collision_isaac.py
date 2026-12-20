"""Headless fixed-base physics smoke test of the combined robot collision compounds."""
import os,json,hashlib
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.asset.importer.urdf')
import omni.kit.commands,omni.usd
from pxr import UsdPhysics,PhysxSchema
import numpy as np
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation
R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
world=World(physics_dt=1/240,rendering_dt=1/60,backend='numpy')
status,c=omni.kit.commands.execute('URDFCreateImportConfig');assert status
c.merge_fixed_joints=True;c.fix_base=True;c.create_physics_scene=False;c.import_inertia_tensor=True;c.distance_scale=1;c.convex_decomp=False
ok,path=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(P),import_config=c,dest_path='');assert ok
stage=omni.usd.get_context().get_stage();collisions=[]
for p in stage.Traverse():
 if p.HasAPI(UsdPhysics.CollisionAPI):
  api=PhysxSchema.PhysxCollisionAPI.Apply(p);api.CreateContactOffsetAttr(.0005);api.CreateRestOffsetAttr(0);collisions.append(str(p.GetPath()))
 for typ in ['angular','linear']:
  if p.HasAPI(UsdPhysics.DriveAPI,typ):
   d=UsdPhysics.DriveAPI(p,typ);d.CreateStiffnessAttr(10000);d.CreateDampingAttr(300);d.CreateMaxForceAttr(500)
robot=world.scene.add(Articulation(prim_paths_expr=path,name='robot'))
world.reset();names=robot.dof_names;fingers=[i for i,n in enumerate(names) if 'finger_joint' in n and n.endswith('1')];assert len(fingers)==2,(names,fingers)
max_error=0.;max_abs=0.;samples=[]
for step in range(960):
 target=.03*min(step/240,1) if step<480 else .03*max(1-(step-480)/240,0)
 q=np.zeros((1,len(names)),np.float32);q[:,fingers]=target
 robot.set_joint_position_targets(q)
 world.step(render=False)
 actual=robot.get_joint_positions();assert np.isfinite(actual).all();max_abs=max(max_abs,float(np.abs(actual).max()))
 if step in [479,959]:
  error=float(np.abs(actual[0,fingers]-target).max());max_error=max(max_error,error);samples.append({'step':step,'target_m':target,'actual_m':actual[0,fingers].tolist(),'error_m':error})
assert max_error<.002,(max_error,samples)
out={'urdf_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'isaacsim_import_passed':True,'physics_steps':960,'physics_dt':1/240,'fixed_base':True,'self_collision_enabled':False,'collision_prims':len(collisions),'gripper_open_close_passed':True,'samples':samples,'maximum_settled_gripper_error_m':max_error,'contact_offset_m':.0005,'rest_offset_m':0,'scope':'Fixed-base import and joint-motion smoke test; no mobile driving, grasp success or exhaustive self-collision proof.'}
(R/'analysis/robot_collision/isaac_validation.json').write_text(json.dumps(out,indent=2));print('ROBOT_COLLISION_ISAAC_PASSED',json.dumps(out),flush=True)
world.stop();app.close()
