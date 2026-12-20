"""Record 14 arm joint motions and physical medicine pinch/lift/hold/release in Isaac Sim."""
import os,json,hashlib,xml.etree.ElementTree as ET,sys
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.asset.importer.urdf')
import omni.kit.commands,omni.usd
from pxr import UsdPhysics,PhysxSchema,UsdShade,Gf
import numpy as np
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation
R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
# Test fixtures follow the hand frames when chassis mounting transforms change.
from robot_grasp_kinematics import fk
zero_frames=fk({})
grasp_centers=[(zero_frames[f'openarm_{side}_hand']@np.array([0,0,.115,1]))[:3] for side in ['left','right']]
review_offset=grasp_centers[0]-np.array([.219275016,.1538949,.138077267])
world=World(physics_dt=1/240,rendering_dt=1/60,backend='numpy')
status,c=omni.kit.commands.execute('URDFCreateImportConfig');assert status
c.merge_fixed_joints=True;c.fix_base=True;c.create_physics_scene=False;c.import_inertia_tensor=True;c.distance_scale=1;c.convex_decomp=False;c.parse_mimic=True;c.self_collision=True
ok,path=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(P),import_config=c,dest_path='');assert ok
stage=omni.usd.get_context().get_stage();collisions=[]
efforts={j.get('name'):float(j.find('limit').get('effort','40')) for j in ET.parse(P).getroot().findall('joint') if j.find('limit') is not None}
for p in stage.Traverse():
 if p.HasAPI(UsdPhysics.CollisionAPI):
  api=PhysxSchema.PhysxCollisionAPI.Apply(p);api.CreateContactOffsetAttr(.0005);api.CreateRestOffsetAttr(0);collisions.append(str(p.GetPath()))
 for typ in ['angular','linear']:
  if p.HasAPI(UsdPhysics.DriveAPI,typ):
   d=UsdPhysics.DriveAPI(p,typ);d.CreateTypeAttr('force' if typ=='linear' else 'acceleration');d.CreateStiffnessAttr(10000);d.CreateDampingAttr(300);d.CreateMaxForceAttr(efforts.get(p.GetName(),40))
robot=world.scene.add(Articulation(prim_paths_expr=path,name='robot'))

from isaacsim.core.prims import SingleRigidPrim
from isaacsim.core.api.materials import PhysicsMaterial
from pxr import UsdGeom,Usd,Sdf
material=PhysicsMaterial('/GripMaterial',static_friction=1.2,dynamic_friction=1.0,restitution=0.)
for p in stage.Traverse():
 if p.HasAPI(UsdPhysics.CollisionAPI):
  UsdShade.MaterialBindingAPI.Apply(p).Bind(material.material,UsdShade.Tokens.weakerThanDescendants,'physics')
ward_material=PhysicsMaterial('/WardMedicineMaterial',static_friction=.85,dynamic_friction=.65,restitution=0.)
objects=[]
for prim in stage.Traverse():
 for schema in prim.GetAppliedSchemas():
  if schema.startswith('PhysxMimicJointAPI:'):
   api=PhysxSchema.PhysxMimicJointAPI(prim,schema.split(':',1)[1]);print('MIMIC_ATTRS',prim.GetName(),[(a.GetName(),a.Get()) for a in prim.GetAttributes() if 'mimic' in a.GetName().lower()],flush=True)
   prim.GetAttribute('physxMimicJoint:'+schema.split(':',1)[1]+':naturalFrequency').Set(1000.);prim.GetAttribute('physxMimicJoint:'+schema.split(':',1)[1]+':dampingRatio').Set(1.)
 if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
  a=PhysxSchema.PhysxArticulationAPI.Apply(prim);a.CreateSolverPositionIterationCountAttr(64);a.CreateSolverVelocityIterationCountAttr(16)
from robot_interaction_physics import configure
physics_settings=configure(stage,path,P)
# Real PhysX steps are recorded; no object position is changed after settling.
import omni.replicator.core as rep
from pxr import UsdLux
import imageio.v2 as imageio
from PIL import Image,ImageDraw
video_dir=R/'analysis/robot_collision/videos';video_dir.mkdir(exist_ok=True)
swap='--swap' in sys.argv;variant='swapped' if swap else 'standard'
camera=UsdGeom.Camera.Define(stage,'/ReviewCamera');camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100));camera.CreateFocalLengthAttr(35);camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(27);camera_op=UsdGeom.Xformable(camera).AddTransformOp()
def aim(pos,target):camera_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*(np.asarray(pos)+review_offset)),Gf.Vec3d(*(np.asarray(target)+review_offset)),Gf.Vec3d(0,0,1)).GetInverse())
aim((1.8,-2.0,1.45),(.13,0,.52))
dome=UsdLux.DomeLight.Define(stage,'/ReviewDome');dome.CreateIntensityAttr(1000)
light=UsdLux.SphereLight.Define(stage,'/ReviewLight');light.CreateIntensityAttr(2500);light.CreateRadiusAttr(.5);UsdGeom.Xformable(light).AddTranslateOp().Set((1,-.7,1.4))
rp=rep.create.render_product(str(camera.GetPath()),(960,720));rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([rp])
writers={k:imageio.get_writer(str(video_dir/(k+'_'+variant+'.mp4')),fps=12,codec='libx264',quality=8,macro_block_size=1) for k in ['arm_motion','medicine_grasp']}
phase='arm_motion';record_step=0;frame_counts={k:0 for k in writers}
def capture_frame():
 global record_step
 record_step+=1
 if record_step%20:return
 rep.orchestrator.step(rt_subframes=2,delta_time=0.0,pause_timeline=False)
 data=rgb.get_data()
 if data is None or len(data)==0:return
 pic=Image.fromarray(data[:,:,:3]);draw=ImageDraw.Draw(pic);draw.rectangle((0,0,960,48),fill=(20,25,30));draw.text((15,12),('14 arm joints: motion test' if phase=='arm_motion' else 'Physical finger grasp | no attachment | '+variant),fill=(255,255,255));writers[phase].append_data(np.asarray(pic));frame_counts[phase]+=1
 if phase=='medicine_grasp':pic.save(video_dir/('latest_grasp_'+variant+'.png'))
 if phase=='arm_motion':pic.save(video_dir/('latest_robot_'+variant+'.png'))
world.reset();names=robot.dof_names
fingers=[i for i,n in enumerate(names) if 'finger_joint' in n]
arm=[i for i,n in enumerate(names) if any(n==f'openarm_{side}_joint{j}' for side in ['left','right'] for j in range(1,8))]
assert len(arm)==14
q=np.zeros((1,len(names)),np.float32);q[:,fingers]=.03
motion=[]
# Each arm joint moves independently and returns; all other joints hold position.
for index in arm:
 amplitude=-.15 if names[index]=='openarm_left_joint2' else .15
 for step in range(360):
  q[0,index]=amplitude*np.sin(np.pi*min(step/240,1)) if step<240 else 0
  robot.set_joint_position_targets(q);world.step(render=False);capture_frame()
  if step==120:
   a=float(robot.get_joint_positions()[0,index]);motion.append({'joint':names[index],'target_rad':float(q[0,index]),'actual_rad':a});assert abs(a-q[0,index])<.03,(names[index],a)
# Reference original ward medicine subtrees with original physics and mass.
world.stop()
ward=R/'ward/standard_patient_ward.usdc'
phase='medicine_grasp';record_step=0;aim((.95,-.85,.60),(.23,0,.18))
stage.DefinePrim('/WardMaterials').GetReferences().AddReference(str(ward),'/World/_materials')
ward_stage=Usd.Stage.Open(str(ward))
source_paths=['/World/Cabinet_medicine_bottle_L1_8_body','/World/Medicine_carton_L0_0'] if swap else ['/World/Medicine_carton_L0_0','/World/Oral_bottle_0_body']
for i,(side,center,source) in enumerate(zip(['left','right'],grasp_centers,source_paths)):
 prim=stage.DefinePrim('/Test_'+side);prim.GetReferences().AddReference(str(ward),source)
 xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.AddTranslateOp().Set(Gf.Vec3d(*center))
 for child in Usd.PrimRange(ward_stage.GetPrimAtPath(source)):
  binding=UsdShade.MaterialBindingAPI(child).GetDirectBindingRel().GetTargets()
  if binding:
   target=stage.GetPrimAtPath(str(prim.GetPath())+str(child.GetPath())[len(source):]);material_path=str(binding[0]).replace('/World/_materials','/WardMaterials');UsdShade.MaterialBindingAPI.Apply(target).Bind(UsdShade.Material(stage.GetPrimAtPath(material_path)))
 obj=world.scene.add(SingleRigidPrim(prim_path='/Test_'+side,name='test_'+side));objects.append(obj)
world.reset()
support_tops=[center[2]-halfheight-.0005 for center,halfheight in zip(grasp_centers,([.0507,.05] if swap else [.05,.03705]))]
for i,(obj,top) in enumerate(zip(objects,support_tops)):
 UsdPhysics.RigidBodyAPI(obj.prim).CreateKinematicEnabledAttr(False)
 table=UsdGeom.Cube.Define(stage,'/Support_'+str(i));table.CreateSizeAttr(1);xf=UsdGeom.Xformable(table);xf.AddTranslateOp().Set(Gf.Vec3d(*grasp_centers[i][:2],top-.01));xf.AddScaleOp().Set(Gf.Vec3f(.14,.14,.02));UsdPhysics.CollisionAPI.Apply(table.GetPrim())
 for collider in Usd.PrimRange(obj.prim):
  if collider.HasAPI(UsdPhysics.CollisionAPI):UsdShade.MaterialBindingAPI.Apply(collider).Bind(ward_material.material,UsdShade.Tokens.strongerThanDescendants,'physics')
q[:]=0;q[:,fingers]=.03
robot.set_joint_positions(q);robot.set_joint_velocities(np.zeros_like(q));robot.set_joint_position_targets(q)
for obj,center in zip(objects,grasp_centers):
 obj.set_world_pose(position=center);obj.set_linear_velocity(np.zeros(3));obj.set_angular_velocity(np.zeros(3))
for step in range(240):robot.set_joint_position_targets(q);world.step(render=False);capture_frame()
for p in stage.Traverse():
 if p.HasAPI(UsdPhysics.DriveAPI,'linear'):
  d=UsdPhysics.DriveAPI(p,'linear');d.CreateStiffnessAttr(1000);d.CreateDampingAttr(80);d.CreateMaxForceAttr(10)
robot.set_gains(kps=np.full((1,len(fingers)),1000,dtype=np.float32),kds=np.full((1,len(fingers)),80,dtype=np.float32),joint_indices=fingers)
robot.set_max_efforts(np.full((1,len(fingers)),10,dtype=np.float32),joint_indices=fingers)
followers=[i for i in fingers if names[i].endswith('2')]
robot.set_gains(kps=np.zeros((1,2),np.float32),kds=np.zeros((1,2),np.float32),joint_indices=followers)
robot.set_max_efforts(np.zeros((1,2),np.float32),joint_indices=followers)
for step in range(480):
 q[:,fingers]=.03*max(1-step/240,0);robot.set_joint_position_targets(q);world.step(render=False);capture_frame()
closed_positions=robot.get_joint_positions()[0].copy()
initial=[obj.get_world_pose()[0].copy() for obj in objects]
for obj in objects:UsdPhysics.RigidBodyAPI(obj.prim).CreateKinematicEnabledAttr(False)
from robot_grasp_kinematics import trajectory as plan_lift
lift=plan_lift(steps=31)
trajectory=[]
for step in range(1200):
 u=min(step/720,1)*30;k=min(int(u),29);alpha=u-k
 for side,(jn,values) in lift.items():q[0,[names.index(n) for n in jn]]=(1-alpha)*values[k]+alpha*values[k+1]
 robot.set_joint_position_targets(q);world.step(render=False);capture_frame()
 if step%120==0:trajectory.append([obj.get_world_pose()[0].tolist() for obj in objects])
final=[obj.get_world_pose()[0].copy() for obj in objects];rises=[float(b[2]-a[2]) for a,b in zip(initial,final)]
Image.fromarray(rgb.get_data()[:,:,:3]).save(video_dir/('grasp_hold_'+variant+'.png'))
# Place onto the physical support before opening, avoiding a force-driven free-drop release.
for step in range(480):
 u=(1-(step+1)/480)*30;k=min(int(u),29);alpha=u-k
 for side,(jn,values) in lift.items():q[0,[names.index(n) for n in jn]]=(1-alpha)*values[k]+alpha*values[k+1]
 robot.set_joint_position_targets(q);world.step(render=False);capture_frame()
placement=[obj.get_world_pose()[0].copy() for obj in objects]
# Open fingers after the objects are physically supported.

for step in range(480):
 q[:,fingers]=.03*min(step/240,1);robot.set_joint_position_targets(q);world.step(render=False);capture_frame()
released=[obj.get_world_pose()[0].copy() for obj in objects]
release_drops=[float(a[2]-b[2]) for a,b in zip(final,released)]
mimic_error=max(abs(float(closed_positions[names.index('openarm_'+side+'_finger_joint1')]-closed_positions[names.index('openarm_'+side+'_finger_joint2')])) for side in ['left','right'])
out={'urdf_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'all_14_arm_joints_motion_passed':True,'dof_names':names,'loaded_mimic_error_m':mimic_error,'release_drops_m':release_drops,'release_method':'Physical lowering onto support, then opening fingers','placed_positions':[x.tolist() for x in placement],'release_passed':all(x>.04 for x in release_drops),'released_positions':[x.tolist() for x in released],'released_on_support':all(x[2]>top-.01 and np.linalg.norm(x[:2]-start[:2])<.10 for x,start,top in zip(released,initial,support_tops)),'joint_samples':motion,'source_ward':str(ward),'source_prims':source_paths,'test_object_mass_kg':([.12,.03] if swap else [.03,.07]),'grasp_initial_positions': [x.tolist() for x in initial],'grasp_final_positions':[x.tolist() for x in final],'object_lift_m':rises,'trajectory':trajectory,'both_grasps_passed':all(x>.04 for x in rises),'fixed_base':True,'self_collision_enabled':True,'object_attachment_used_during_lift':False,'finger_friction_static':1.2,'finger_friction_dynamic':1.0,'medicine_friction_static':.85,'medicine_friction_dynamic':.65,'gripper_max_force_N':10,'final_joint_positions':robot.get_joint_positions().tolist(),'contact_offset_m':.0005}
for writer in writers.values():writer.close()
out['video_frames']=frame_counts;out['physics_settings']=physics_settings
(R/('analysis/robot_collision/motion_grasp_'+variant+'_validation.json')).write_text(json.dumps(out,indent=2));print('MOTION_GRASP_RESULT',json.dumps(out),flush=True)
assert out['both_grasps_passed'],rises
assert out['release_passed'],release_drops
assert out['released_on_support'],released
assert mimic_error<.0002,mimic_error
if ET.parse(P).getroot().find("link[@name='openarm_head_camera_bracket']") is not None:
 dome.CreateColorAttr(Gf.Vec3f(.16,.20,.25));dome.CreateIntensityAttr(700)
 preview_dir=R/'analysis/head_camera_mount';preview_dir.mkdir(exist_ok=True)
 for name,pos,target in [('installed_head_rear',(-.45,-.75,1.15),(.20,0,1.0)),('installed_head_front',(1.0,-.8,1.2),(.20,0,.99)),('installed_robot',(1.5,-1.65,1.35),(.13,0,.52))]:
  aim(pos,target);rep.orchestrator.step(rt_subframes=8,delta_time=0.0,pause_timeline=False);Image.fromarray(rgb.get_data()[:,:,:3]).save(preview_dir/(name+'.png'))
if ET.parse(P).getroot().find("link[@name='realsense_head_d435i_housing']") is not None:
 camera_dir=R/'analysis/realsense_installation';camera_dir.mkdir(exist_ok=True)
 for name,pos,target in [('head_camera_close',(.60,-.05,1.03),(.25,0,1.22)),('left_wrist_camera_close',(.58,.42,.38),(.29,.154,.24)),('right_wrist_camera_close',(.58,-.42,.38),(.29,-.154,.24))]:
  aim(pos,target);rep.orchestrator.step(rt_subframes=8,delta_time=0.0,pause_timeline=False);Image.fromarray(rgb.get_data()[:,:,:3]).save(camera_dir/(name+'.png'))
world.stop();rgb.detach();rp.destroy();app.close()
