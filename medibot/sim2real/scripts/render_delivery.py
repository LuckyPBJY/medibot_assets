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
    # Replay measured poses. One microsecond flushes PhysX to the render stage.
    import imageio_ffmpeg
    from PIL import ImageDraw,ImageFont
    transit='--route' in sys.argv
    states=np.load(OUT/'room1.npy')[:2493]
    states=states[702::4] if transit else states[:702]
    name='02_forward' if transit else '01_pharmacy'
    finish='--finish' in sys.argv
    if finish:
        states=np.concatenate([np.load(OUT/'carton.npy')[:423],np.load(OUT/'hung.npy')])
        name='03_bedside'
        if '--tail' in sys.argv:name='03_release'
    preview='--inspect' in sys.argv


    r.world.set_simulation_dt(physics_dt=1e-6,rendering_dt=1/60)
    views=DeliveryViews(r,head_pitch=64)
    views.capture(5)
    labels=['药房  ·  夹取输液瓶','药房  ·  夹取药盒','药房  ·  提篮','前往 01 号病房']
    font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',26)
    if not preview:
        writer=imageio_ffmpeg.write_frames(str(OUT/(name+'.mp4')),(1920,1080),fps=30,macro_block_size=1,
            codec='libx264',quality=None,output_params=['-crf','16','-preset','veryfast','-movflags','+faststart'])
        writer.send(None)
    for i,row in enumerate(states):
        if '--tail' in sys.argv and i<1440:continue
        if preview and i not in (0,25,55,92,122,161,213,254,278,333,390,425,510,630,900,1130,1345,1410,len(states)-1):continue
        if finish:
            u=min(1.,i/40)
            views.follow=1-u*u*(3-2*u)
            views.head_pitch=64-7*np.clip((i-1000)/90,0,1)
        if transit:
            w=min(1.,i/24)
            views.follow=w*w*(3-2*w)
        robot.set_world_poses(positions=row[None,:3].copy(),orientations=row[None,3:7].copy())
        robot.set_joint_positions(row[None,7:33].copy())
        objects.set_world_poses(positions=row[33:42].reshape(3,3).copy(),orientations=row[42:].reshape(3,4).copy())
        r.world.step(render=False)
        rgb=views.capture(3 if preview or ('--tail' in sys.argv and i==1440) else 1)
        im=Image.fromarray(rgb)
        d=ImageDraw.Draw(im)
        label='前往 01 号病房   ×4' if transit else labels[sum(i>=t*30 for t in (7.7,17.0,23.4))]
        if finish:
            label=['病房 01  ·  放下提篮','病房 01  ·  取出药盒','病房 01  ·  取出吊瓶','病房 01  ·  调整站位','病房 01  ·  夹起吊瓶','病房 01  ·  对准挂钩','病房 01  ·  穿环挂瓶','病房 01  ·  松爪撤离'][sum(i>=t for t in [210,423,670,854,1033,1287,1433])]
        d.rounded_rectangle((1620,994,1898,1056),radius=12,fill=(12,26,35))
        d.text((1759,1024),label,font=font,fill='white',anchor='mm')
        if preview or i%100==0:
            im.save(OUT/f'{name}_{i}.png')
            print('RENDER',i,flush=True)
        if not preview:writer.send(im.tobytes())
    if not preview:writer.close()
    print('DONE',len(states),flush=True)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
finally:app.close()
