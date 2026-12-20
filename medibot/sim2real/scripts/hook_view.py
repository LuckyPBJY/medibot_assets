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
    args = SimpleNamespace(scene='floor',x=-1.406,y=3.670,gui=False,video=None,
                           preview_image=None,test_faults=False,grasp_fixtures=False)
    r = Runtime(app,args)
    robot = r.robot
    robot.set_world_poses(positions=np.array([[args.x,args.y,r.cfg['physics']['spawn_z']]],np.float32),
                          orientations=np.array([[2**-.5,0,0,2**-.5]],np.float32))
    q = robot.get_joint_positions().copy()
    for side in ARM_NAMES:
        q[0,r.index[ARM_NAMES[side][3]]] = np.pi/2
    robot.set_joint_positions(q)
    robot.set_joint_position_targets(q)
    for _ in range(8):
        r.world.step(render=False)
    print("POSE",robot.get_world_poses(),robot.get_joint_positions(),flush=True)
    from delivery_ik import Arm,down
    arm=Arm(r.model)
    from isaacsim.core.prims import RigidPrim
    bottle=RigidPrim('/HospitalFloor/Pharmacy/Stock/Cabinet_medicine_bottle_L0_0_body/Body')
    bottle.initialize()
    ids=[r.index[n] for n in ARM_NAMES['left']]
    active=ids+[r.index[n] for n in ARM_NAMES['right']]
    path=[(.470,.950,0),(.470,.950,0),(.528,.971,21),(.56,.968,33),
          (.58,.954,35),(.597,.939,35),(.612,.927,27),(.615,.924,14),
          (.615,.922,0),(.615,.922,0),(.49,.922,0),(.49,.922,0)]
    joints=[]
    for x,z,p in path:
        t=np.deg2rad(p)
        pos=[x+.065-.105*np.sin(t),.154,z-.3205-.105*np.cos(t)]
        joints.append(arm.solve(pos,down(90-p),verbose=True))
    q[0,ids]=joints[0]
    for j in (1,2):q[0,r.index[f'openarm_left_finger_joint{j}']]=.0232
    robot.set_joint_positions(q)
    robot.set_joint_velocities(np.zeros_like(q))
    robot.set_joint_position_targets(q)
    bottle.set_world_poses(positions=np.array([[-1.406-.154,3.735+.470,.880]],np.float32),
        orientations=np.array([[0,1,0,0]],np.float32))
    bottle.set_velocities(np.zeros((1,6),np.float32))
    views=DeliveryViews(r,head_pitch=57,head_width=1280)
    import imageio_ffmpeg,json
    views.capture(5)
    def stream(name,size):
        w=imageio_ffmpeg.write_frames(str(OUT/name),size,fps=30,macro_block_size=1,
            codec='libx264',quality=None,output_params=['-crf','16','-preset','veryfast','-movflags','+faststart'])
        w.send(None)
        return w
    writer=stream('hook_test.mp4',(1920,1080))
    head=stream('D435i_hook.mp4',(1280,800))
    frame=0
    trace=[]
    joints.extend([joints[-1]]*3)
    for i,(a,b) in enumerate(zip(joints,joints[1:])):
        q[0,r.index['openarm_left_finger_joint1']]=.012 if i<8 else .041
        for tick in range(220):
            u=(tick+1)/220
            q[0,ids]=a+(b-a)*u*u*(3-2*u)
            actual=robot.get_joint_positions()
            ref=q.copy()
            ref[0,active]+=6*(q[0,active]-actual[0,active])
            robot.set_joint_position_targets(ref)
            r.world.step(render=False)
            n=i*220+tick+1
            if n>=round((frame+1)/(30*r.dt)):
                rgb=views.capture()
                writer.send(rgb.tobytes())
                head.send(views.head.tobytes())
                frame+=1
            if n%4==0:
                xyz,quat=bottle.get_world_poses()
                trace.append([n*r.dt,*xyz[0].tolist(),*quat[0].tolist(),float(actual[0,r.index['openarm_left_finger_joint1']]),*arm.fk(actual[0,ids])[:3,3].tolist()])
        print('TIP',i,arm.fk(actual[0,ids])[:3,3],robot.get_world_poses()[0],flush=True)
        print('BOTTLE',i,bottle.get_world_poses(),flush=True)
        Image.fromarray(views.capture(4)).save(OUT/f'insert{i}.png')
        views.head.save(OUT/f'head{i}.png')
    writer.close()
    head.close()
    (OUT/'hook_trace.json').write_text(json.dumps(trace))
    print('DONE',frame,flush=True)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
finally:app.close()
