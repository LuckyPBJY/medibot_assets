"""Unfixed-base floor/forward/crab smoke test, recorded with real PhysX steps."""
import os,json,hashlib
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.asset.importer.urdf')
import omni.kit.commands,omni.usd
from pxr import UsdGeom,UsdPhysics,PhysxSchema,UsdLux,Gf
import numpy as np
from scipy.spatial.transform import Rotation
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation
from robot_interaction_physics import configure
import omni.replicator.core as rep
import imageio.v2 as imageio
from PIL import Image,ImageDraw

R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
O=R/'analysis/ranger_mini_v3_replacement'
ground=json.loads((O/'replacement.json').read_text())['base_link_height_above_ground_m']
world=World(physics_dt=1/240,rendering_dt=1/60,backend='numpy')
world.scene.add_default_ground_plane(static_friction=.9,dynamic_friction=.8,restitution=0)
ok,c=omni.kit.commands.execute('URDFCreateImportConfig');assert ok
c.merge_fixed_joints=True;c.fix_base=False;c.create_physics_scene=False;c.import_inertia_tensor=True
c.distance_scale=1;c.convex_decomp=False;c.parse_mimic=True;c.self_collision=True
ok,path=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(P),import_config=c,dest_path='');assert ok
stage=omni.usd.get_context().get_stage();configure(stage,path,P)
for prim in stage.Traverse():
    if not prim.HasAPI(UsdPhysics.DriveAPI,'angular'):continue
    name=prim.GetName();drive=UsdPhysics.DriveAPI(prim,'angular')
    if 'steering' in name:
        drive.CreateTypeAttr('force');drive.CreateStiffnessAttr(250);drive.CreateDampingAttr(25);drive.CreateMaxForceAttr(5)
    elif name in [f'{s}_wheel_joint' for s in ['fr','fl','rl','rr']]:
        drive.CreateTypeAttr('force');drive.CreateStiffnessAttr(0);drive.CreateDampingAttr(25);drive.CreateMaxForceAttr(20)
robot=world.scene.add(Articulation(prim_paths_expr=path,name='robot',positions=np.array([[0,0,ground+.003]])))
cam=UsdGeom.Camera.Define(stage,'/ChassisReviewCamera');cam.CreateFocalLengthAttr(35)
cam.CreateHorizontalApertureAttr(36);cam.CreateVerticalApertureAttr(27)
cam.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(1.8,-2.1,1.55),Gf.Vec3d(0,0,.65),Gf.Vec3d(0,0,1)).GetInverse())
dome=UsdLux.DomeLight.Define(stage,'/Dome');dome.CreateIntensityAttr(1200)
rp=rep.create.render_product(str(cam.GetPath()),(960,720));rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([rp])
video=O/'ranger_mini_v3_motion.mp4';writer=imageio.get_writer(str(video),fps=12,codec='libx264',quality=8,macro_block_size=1)
world.reset();names=robot.dof_names
steer=[i for i,n in enumerate(names) if 'steering' in n]
wheels=[i for i,n in enumerate(names) if n in [f'{s}_wheel_joint' for s in ['fr','fl','rl','rr']]]
fingers=[i for i,n in enumerate(names) if 'finger_joint' in n]
assert len(steer)==4 and len(wheels)==4
q=np.zeros((1,len(names)),np.float32);q[:,fingers]=.03
robot.set_joint_positions(q);robot.set_joint_velocities(np.zeros_like(q))
frames=0;steps=0;max_tilt=0.;max_height_error=0.;samples=[]
def pose():
    positions,orientations=robot.get_world_poses()
    return positions[0].copy(),orientations[0].copy()
def run(label,seconds,omega=0.,angle=0.,from_angle=None):
    global frames,steps,max_tilt,max_height_error
    count=int(seconds*240)
    for k in range(count):
        q[:,steer]=angle if from_angle is None else from_angle+(angle-from_angle)*min((k+1)/count,1)
        velocity=np.zeros_like(q);velocity[:,wheels]=omega
        robot.set_joint_position_targets(q);robot.set_joint_velocity_targets(velocity)
        world.step(render=False);steps+=1
        positions,orientation=pose();actual=robot.get_joint_positions()
        assert np.isfinite(actual).all() and np.isfinite(positions).all()
        euler=Rotation.from_quat(orientation[[1,2,3,0]]).as_euler('xyz')
        max_tilt=max(max_tilt,float(np.abs(euler[:2]).max()))
        max_height_error=max(max_height_error,abs(float(positions[2])-ground))
        if steps%20==0:
            rep.orchestrator.step(rt_subframes=2,delta_time=0.,pause_timeline=False)
            data=rgb.get_data();assert data is not None and len(data)
            picture=Image.fromarray(data[:,:,:3]);draw=ImageDraw.Draw(picture)
            draw.rectangle((0,0,960,45),fill=(20,25,30));draw.text((12,12),'Ranger Mini 3.0 | '+label+' | free base / physical contacts',fill=(255,255,255))
            writer.append_data(np.asarray(picture));frames+=1
            picture.save(O/'latest_chassis_motion.png')
    pos,orientation=pose();samples.append({'phase':label,'position_m':pos.tolist(),'orientation_wxyz':orientation.tolist(),
        'steering_positions_rad':robot.get_joint_positions()[0,steer].tolist(),
        'wheel_velocities_rad_s':robot.get_joint_velocities()[0,wheels].tolist()})
    return pos

start=run('settle',2)
forward=run('forward',2,omega=.5)
stop=run('stop',1)
# The vendor example's 5 Nm steering limit can stall a stationary loaded tire.
# Turn while slowly rolling, as distinct from a standstill steering guarantee.
run('steer while slowly rolling',3,omega=.15,angle=np.pi/2,from_angle=0)
steered=run('hold steering',1,angle=np.pi/2)
pre_crab_steer_error=float(np.max(np.abs(robot.get_joint_positions()[0,steer]-np.pi/2)))
crab=run('crab sideways',2,omega=.5,angle=np.pi/2)
end=run('final stop',1,angle=np.pi/2)
steer_error=float(np.max(np.abs(robot.get_joint_positions()[0,steer]-np.pi/2)))
writer.close()
result={'urdf_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'fixed_base':False,'self_collision_enabled':True,
    'physics_dt_s':1/240,'physics_steps':steps,'floor_contacts_and_gravity':True,
    'forward_displacement_m':(forward-start).tolist(),'crab_displacement_m':(crab-steered).tolist(),
    'maximum_roll_pitch_rad':max_tilt,'maximum_height_error_m':max_height_error,
    'settled_steering_error_rad':steer_error,'pre_crab_steering_error_rad':pre_crab_steer_error,
    'steering_policy':'5 Nm vendor example limit; slowly rolling while changing direction. Stationary loaded 90-degree steering was observed to stall under tire friction and is not certified.',
    'samples':samples,'video':str(video.relative_to(R)),
    'video_frames':frames,'video_fps':12,'scope':'Low-speed flat-floor forward and crab smoke test; not navigation or terrain certification.',
    'passed':bool(forward[0]-start[0]>.04 and steered[1]-crab[1]>.04 and steer_error<.12 and max_tilt<.10 and max_height_error<.025)}
(O/'physics_validation.json').write_text(json.dumps(result,indent=2));print('MINI_V3_PHYSICS',json.dumps(result),flush=True)
assert result['passed'],result
world.stop();rgb.detach();rp.destroy();app.close()
