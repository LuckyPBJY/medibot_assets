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
    from fleet_timeline import schedule,load,room_transform
    from pxr import UsdPhysics,Usd
    from omni.physx import get_physx_scene_query_interface
    n=int(sys.argv[1])
    mode=sys.argv[2]
    begin=int(sys.argv[3])
    stop=int(sys.argv[4])
    timeline=list(schedule(n,mode))
    name=f'ward{n}_{mode}_{begin:04d}'
    assert len(timeline)>begin
    print('TIMELINE',name,len(timeline),flush=True)
    for prim in Usd.PrimRange(r.stage.GetPrimAtPath('/colliders')):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            assert not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
    assert sum(p.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() for p in Usd.PrimRange(r.stage.GetPrimAtPath(r.robot_path)))==386
    query=get_physx_scene_query_interface()
    for y in [-.1,0,.1]:
        assert not query.raycast_closest((-1,y,.68),(1,0,0),2)['hit']
    # Previous deliveries remain visible in their original rooms.
    from pxr import Gf
    for k in range(1,n):
        state=room_transform(load('hung')[-1],k)
        for j,path in enumerate([bottle_path,carton_path]):
            prim=r.stage.DefinePrim(f'/PastDelivery{k}_{j}','Xform')
            prim.GetReferences().AddInternalReference(path)
            UsdPhysics.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr().Set(False)
            tr=UsdGeom.Xformable(prim)
            tr.ClearXformOpOrder()
            mat=np.eye(4)
            mat[:3,3]=state[36+3*j:39+3*j]
            mat[:3,:3]=Rotation.from_quat(np.roll(state[46+4*j:50+4*j],-1)).as_matrix()
            tr.AddTransformOp(opSuffix='history').Set(Gf.Matrix4d(mat.T.tolist()))
    r.world.set_simulation_dt(physics_dt=1e-6,rendering_dt=1/60)
    views=DeliveryViews(r,head_pitch=64)
    views.subframes=1
    font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',26)
    writer=imageio_ffmpeg.write_frames(str(OUT/(name+'.mp4')),(1920,1080),fps=30,macro_block_size=1,
            codec='libx264',quality=None,output_params=['-crf','16','-preset','veryfast','-movflags','+faststart'])
    writer.send(None)
    for i,(row,w,angle,label) in enumerate(timeline[begin:stop],begin):
        views.follow=w
        views.head_pitch=angle
        robot.set_world_poses(positions=row[None,:3].copy(),orientations=row[None,3:7].copy())
        robot.set_joint_positions(row[None,7:33].copy())
        objects.set_world_poses(positions=row[33:42].reshape(3,3).copy(),orientations=row[42:].reshape(3,4).copy())
        r.world.step(render=False)
        im=Image.fromarray(views.capture(6 if i==begin else 1))
        d=ImageDraw.Draw(im)
        d.rounded_rectangle((1620,994,1898,1056),radius=12,fill=(12,26,35))
        d.text((1759,1024),label,font=font,fill='white',anchor='mm')
        if i%100==0 or i==begin:
            im.save(OUT/f'{name}_{i}.jpg',quality=90)
            print('RENDER',i,flush=True)
        writer.send(im.tobytes())
    writer.close()
    print('DONE',name,i+1-begin,flush=True)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
finally:app.close()
