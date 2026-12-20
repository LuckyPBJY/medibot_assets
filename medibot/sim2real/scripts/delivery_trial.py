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
    args = SimpleNamespace(scene='floor',x=8.782,y=2.32,gui=False,video=None,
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
    from scipy.spatial.transform import Rotation
    from isaacsim.core.prims import RigidPrim
    bottle = RigidPrim('/HospitalFloor/Pharmacy/Stock/Cabinet_medicine_bottle_L0_0_body/Body')
    bottle.initialize()
    def down(a,b):
        return [a,b,b-a]
    travel=[0,np.pi/2,0]
    low=down(-.35916,.69199)
    high=down(-.2331,1.20139)
    points=[(0,travel,.044),(.45,travel,.044),(2.3,high,.039),(3.2,low,.039),
            (3.55,low,.039),(4.1,low,.012),(4.35,low,.012),(5.3,high,.012),(6,high,.012)]
    ids=[r.index[n] for n in ARM_NAMES['left']+ARM_NAMES['right']]
    left=[ids[i] for i in [0,3,6]]
    finger=r.index['openarm_left_finger_joint1']
    render='--video' in sys.argv
    if render:
        import imageio_ffmpeg
        views=DeliveryViews(r)
        views.capture(5)
        writer=imageio_ffmpeg.write_frames(str(OUT/'medibot_grasp.mp4'),(1920,1080),fps=30,macro_block_size=1,
                codec='libx264',output_params=['-crf','16','-preset','veryfast','-movflags','+faststart'],quality=None)
        writer.send(None)
    tick=0
    frame=0
    for (t0,a,g),(t1,b,h) in zip(points,points[1:]):
        while tick<round(t1/r.dt):
            u=(tick*r.dt-t0)/(t1-t0)
            w=u*u*(3-2*u)
            q[0,left]=np.array(a)*(1-w)+np.array(b)*w
            q[0,finger]=g*(1-w)+h*w
            v=np.zeros_like(q)
            v[0,left]=(np.array(b)-a)*6*u*(1-u)/(t1-t0)
            actual=robot.get_joint_positions()
            ref=q.copy()
            ref[0,ids]+=6*(q[0,ids]-actual[0,ids])
            robot.set_joint_position_targets(ref)
            robot.set_joint_velocity_targets(v)
            r.world.step(render=False)
            tick+=1
            if tick%100==0:
                pos,rot=robot.get_world_poses()
                hand=r.model.fk(dict(zip(r.names,actual[0])))['openarm_left_hand']
                tip=pos[0]+Rotation.from_quat(rot[0,[1,2,3,0]]).apply((hand@[0,0,.08604,1])[:3])
                print('CHECK',tick,tip.round(4),bottle.get_world_poses()[0][0].round(4),actual[0,finger].round(4),actual[0,left].round(3),flush=True)
            if render and tick>=round((frame+1)/30/r.dt):
                rgb=views.capture()
                if frame in (2,65,108,133,170):Image.fromarray(rgb).save(OUT/f'view{frame}.png')
                writer.send(rgb.tobytes())
                frame+=1
    if render:writer.close()
    print('DONE',frame,flush=True)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
finally:
    app.close()
