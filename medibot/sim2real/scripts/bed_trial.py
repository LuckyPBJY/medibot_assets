"""Run a standalone delivery rehearsal in an isolated ROS domain."""
import os, sys, subprocess, importlib.util, traceback
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'analysis/delivery'
OUT.mkdir(parents=True,exist_ok=True)
if os.environ.get('MEDIBOT_DELIVERY_BOOT') != '1':
    package = Path(next(iter(importlib.util.find_spec('isaacsim').submodule_search_locations)))
    bridge = package/'exts/isaacsim.ros2.bridge/humble'
    os.environ.update(MEDIBOT_DELIVERY_BOOT='1', ROS_DOMAIN_ID='83', ROS_DISTRO='humble',
                      OMNI_KIT_ACCEPT_EULA='YES', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      PYTHONPATH=str(bridge/'rclpy')+os.pathsep+str(ROOT/'sim2real/src'),
                      LD_LIBRARY_PATH=str(bridge/'lib')+os.pathsep+os.environ.get('LD_LIBRARY_PATH',''))
    os.execv(sys.executable,[sys.executable,*sys.argv])

from isaacsim import SimulationApp
app = SimulationApp({'headless':True,'width':1920,'height':1080})
try:
    import numpy as np
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.asset.importer.urdf')
    enable_extension('isaacsim.ros2.bridge')
    from medibot_lowlevel.isaac_runtime import Runtime
    from medibot_lowlevel.model import ARM_NAMES
    from delivery_camera import DeliveryViews
    from PIL import Image
    from pxr import UsdGeom,Gf
    args = SimpleNamespace(scene='floor',x=8.782,y=2.36,gui=False,video=None,
                           preview_image=None,test_faults=False,grasp_fixtures=False)
    r = Runtime(app,args)
    robot = r.robot
    from delivery_ik import Arm,down
    from isaacsim.core.prims import RigidPrim
    from scipy.spatial.transform import Rotation
    basket=r.stage.DefinePrim('/MedicineBasket','Xform')
    basket.GetReferences().AddReference(str(ROOT/'assets/medicine_basket/medicine_basket.usdc'),'/MedicineBasket')
    xf=UsdGeom.Xformable(basket)
    xf.AddTranslateOp().Set(Gf.Vec3d(8.775,2.85,.501))
    xf.AddRotateZOp().Set(90.)
    stock='/HospitalFloor/Pharmacy/Stock/Cabinet_medicine_'
    bottle_path=stock+'bottle_L0_0_body/Body'
    carton_path=stock+'carton_L0_0/Body'
    # Leave a work area at the front of the pharmacy counter.
    spare=RigidPrim(stock+'carton_L0_2/Body',reset_xform_properties=False)
    spare.initialize()
    spare.set_world_poses(positions=spare.get_world_poses()[0]+np.array([[0,.265,0]],np.float32))
    r.world.step(render=False)
    objects=RigidPrim(['/MedicineBasket',bottle_path,carton_path],reset_xform_properties=False)
    objects.initialize()
    print('OBJECTS',objects.prim_paths,objects.get_world_poses(),flush=True)
    arm=Arm(r.model)
    ids=[r.index[n] for n in ARM_NAMES['left']]
    active=ids+[r.index[n] for n in ARM_NAMES['right']]
    finger=r.index['openarm_left_finger_joint1']
    robot.set_world_poses(positions=np.array([[args.x,args.y,r.cfg['physics']['spawn_z']]],np.float32),
                          orientations=np.array([[2**-.5,0,0,2**-.5]],np.float32))
    q=robot.get_joint_positions().copy()
    for side in ARM_NAMES:q[0,r.index[ARM_NAMES[side][3]]]=np.pi/2
    robot.set_joint_positions(q)
    robot.set_joint_position_targets(q)
    for _ in range(40):r.world.step(render=False)
    samples=[]
    ticks=0
    def advance():
        global ticks
        r.world.step(render=False)
        ticks+=1
        if ticks>=round((len(samples)+1)/(30*r.dt)):
            samples.append(np.concatenate([*[a.flatten() for a in robot.get_world_poses()],robot.get_joint_positions()[0],*[a.flatten() for a in objects.get_world_poses()]]))
    def save():
        np.save(OUT/'bed_states.npy',np.stack(samples))
        print('SAMPLES',len(samples),flush=True)
    right=Arm(r.model,'right')
    right_ids=[r.index[n] for n in ARM_NAMES['right']]
    grip=r.index['openarm_right_finger_joint1']
    def carry(sec,target,g,side='right',drive=0.):
        ix,fi=(right_ids,grip) if side=='right' else (ids,finger)
        a=q[0,ix].copy()
        opening=q[0,fi]
        steps=round(sec/r.dt)
        for tick in range(steps):
            u=(tick+1)/steps
            w=u*u*(3-2*u)
            q[0,ix]=a+(target-a)*w
            q[0,fi]=opening+(g-opening)*w
            actual=robot.get_joint_positions()
            ref=q.copy()
            ref[0,active]+=6*(q[0,active]-actual[0,active])
            robot.set_joint_position_targets(ref)
            vel=np.zeros_like(q)
            vel[0,r.wheel_i]=drive*6*u*(1-u)/r.model.wheel_radius
            robot.set_joint_velocity_targets(vel)
            advance()
        pos,rot=objects.get_world_poses()
        print('CARRY',right.fk(actual[0,right_ids])[:3,3].round(3),round(actual[0,grip],4),pos.astype(float).round(4).tolist(),Rotation.from_quat(rot[:,[1,2,3,0]]).as_matrix()[0,:,2].round(2),flush=True)
    # Resume physical testing from the recorded settled bedside state.
    state=np.load(OUT/'room1.npy')[2492]
    robot.set_world_poses(positions=state[None,:3].copy(),orientations=state[None,3:7].copy())
    robot.set_joint_positions(state[None,7:33].copy())
    robot.set_joint_velocities(np.zeros_like(q))
    robot.set_velocities(np.zeros((1,6),np.float32))
    q[:]=state[None,7:33]
    q[0,grip]=0
    objects.set_world_poses(positions=state[33:42].reshape(3,3).copy(),orientations=state[42:].reshape(3,4).copy())
    objects.set_velocities(np.zeros((3,6),np.float32))
    robot.set_joint_position_targets(q)
    for _ in range(80):advance()
    def local():
        pos,rot=objects.get_world_poses()
        bp,br=robot.get_world_poses()
        inv=Rotation.from_quat(br[0,[1,2,3,0]]).inv()
        return inv.apply(pos-bp[0]),(inv*Rotation.from_quat(rot[:,[1,2,3,0]])).as_matrix()
    def grab_move(sec,pt,rot,g,side='right'):
        model,idx=(right,right_ids) if side=='right' else (arm,ids)
        target=model.solve(pt,rot,q[0,idx],True)
        carry(sec,target,g,side)
        print('REL',local()[0].round(4),flush=True)
    print('RELSTART',local(),flush=True)
    for sec,x,y,z,g in [(1,.55,-.10,.408,0),(.95,.54,-.08,.37,0),(.75,.54,-.08,.356,0),
                          (.9,.54,-.145,.343,0),(.9,.54,-.196,.325,0),(.5,.54,-.196,.325,.025),(.8,.54,-.196,.416,.03)]:
        grab_move(sec,[x,y,z],down(90),g)
    carry(1,right.home,.04)
    print('RELEND',local(),flush=True)
    for sec,x,y,z,pitch,yaw,g in [
        (1.4,.508,-.099,.35,22,18,.033),(.9,.514,-.115,.236,5,10,.022),
        (.45,.514,-.115,.236,5,10,.002),(.95,.518,-.115,.372,23,10,.002),
        (1,.49,.021,.36,30,0,.002)]:
        grab_move(sec,[x,y,z],down(pitch,yaw),g)
    print('CARTON',local(),flush=True)
    for sec,x,y,z,pitch,yaw,g in [(1,.577,.028,.262,38,5,.002),(.5,.577,.028,.262,38,5,.041),(.9,.5,.022,.36,27,0,.04),(1,.54,-.12,.366,30,-18,.038),(.85,.555,-.117,.246,22,-18,.034),(.4,.555,-.117,.246,22,-18,.007),(1,.53,-.125,.397,32,-18,.007)]:
        grab_move(sec,[x,y,z],down(pitch,yaw),g)
    print('UNLOAD',local(),flush=True)
    save()
    print('DONE',flush=True)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
finally:app.close()
