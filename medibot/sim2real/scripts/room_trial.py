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
        np.save(OUT/'room1.npy',np.stack(samples))
        print('SAMPLES',len(samples),flush=True)
    seq=[(arm.home,.044)]
    def move(seconds,x,y,z,p,g):
        target=arm.solve([x,y,z],down(p),seq[-1][0],True)
        seq.append((target,g,seconds))
    move(1.6,.445,.154,.28,0,.037)
    move(.85,.441,.154,.201,0,.037)
    move(.45,.441,.154,.201,0,.012)
    move(.85,.441,.154,.28,0,.012)
    move(1,.475,.154,.41,39,.012)
    move(1,.48,.032,.408,38,.012)
    move(.75,.48,.032,.307,32,.012)
    move(.4,.48,.032,.307,32,.033)
    move(.8,.48,.032,.417,38,.033)
    move(1.4,.463,.323,.353,26,.033)
    move(.9,.448,.339,.27,0,.032)
    move(.8,.448,.339,.207,0,.032)
    move(.45,.448,.339,.207,0,.003)
    move(.8,.448,.339,.27,0,.003)
    move(.9,.463,.323,.353,26,.003)
    move(1.5,.49,.08,.393,28,.003)
    move(1,.49,-.012,.349,18,.003)
    move(.4,.49,-.012,.349,18,.026)
    move(.8,.49,.0,.42,34,.026)
    for i,((a,g,*_),(b,h,dt)) in enumerate(zip(seq,seq[1:])):
        steps=round(dt/r.dt)
        for tick in range(steps):
            u=(tick+1)/steps
            w=u*u*(3-2*u)
            q[0,ids]=a+w*(b-a)
            q[0,finger]=g+w*(h-g)
            actual=robot.get_joint_positions()
            ref=q.copy()
            ref[0,active]+=6*(q[0,active]-actual[0,active])
            robot.set_joint_position_targets(ref)
            advance()
        pos,rot=objects.get_world_poses()
        print('PACK',i,arm.fk(actual[0,ids])[:3,3].round(3),round(actual[0,finger],4),pos.astype(float).round(4).tolist(),Rotation.from_quat(rot[:,[1,2,3,0]]).as_matrix()[:,:,2].round(2),flush=True)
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
    carry(1.4,arm.home,.032,'left')
    def reach(sec,x,y,z,g):
        target=right.solve([x,y,z],down(90),q[0,right_ids])
        carry(sec,target,g)
    reach(1.1,.417,-.0535,.385,.018)
    reach(.6,.42,-.0535,.338,.018)
    reach(.75,.486,-.0535,.334,.018)
    reach(.45,.486,-.0535,.334,0)
    reach(1,.486,-.0535,.428,0)
    carry(1.45,right.home,0)
    save()
    from medibot_lowlevel.chassis import wrap
    def pose():
        p,o=robot.get_world_poses()
        return np.r_[p[0,:2],Rotation.from_quat(o[0,[1,2,3,0]]).as_euler('xyz')[2]]
    def drive(axis,dest,maxvel):
        sign=1 if axis==2 else 0
        vel=0
        start=pose()
        for step in range(2000):
            x,y,theta=pose()
            delta=wrap(dest-theta) if sign else dest-[x,y][axis]
            if not sign:delta*=np.sign([np.cos(theta),np.sin(theta)][axis])
            accel=1.1 if sign else .65
            speed=np.sign(delta)*min(maxvel,np.sqrt(abs(delta)*1.4*accel),abs(delta)*3)
            if abs(delta)<.002 and abs(vel)<.01:break
            vel+=np.clip(speed-vel,-accel*.02,accel*.02)
            heading=np.pi if axis==0 else np.pi/2
            offset=y if axis==0 else x-start[0]
            correction=wrap(heading-theta)*3+np.sign(vel)*offset*1.4
            twist=[0.,0.,vel] if sign else [vel,0.,np.clip(correction,-abs(vel),abs(vel))]
            steer,speeds=r.base.kinematics.inverse(twist,robot.get_joint_positions()[0,r.steer_i])
            if step==0:
                for j in range(160):wheel_step(steer,np.zeros(4))
            for j in range(8):wheel_step(steer,speeds)
            if step%100==0:print('DRIVE',pose().round(3),objects.get_world_poses()[0][:,2],flush=True)
        for j in range(90):wheel_step(steer,np.zeros(4))
        print('ARRIVED',axis,dest,pose().round(4),objects.get_world_poses()[0],flush=True)
    def wheel_step(steer,speeds):
        q[0,r.steer_i]=steer
        actual=robot.get_joint_positions()
        ref=q.copy()
        ref[0,active]+=6*(q[0,active]-actual[0,active])
        robot.set_joint_position_targets(ref)
        v=np.zeros_like(q)
        v[0,r.wheel_i]=speeds
        robot.set_joint_velocity_targets(v)
        advance()
    drive(1,0.,.8)
    drive(2,np.pi,.72)
    drive(0,-5.35,1.05)
    drive(2,np.pi/2,.72)
    drive(1,3.50,.75)
    save()
    from delivery_route import Navigator
    nav=Navigator(r,wheel_step)
    nav.move(2,0)
    nav.move(0,-1.08,0)
    nav.move(2,np.pi/2)
    nav.move(1,3.77,np.pi/2,.35)
    save()
    print('ATCABINET',nav.pose(),objects.get_world_poses(),flush=True)
    reach(1,.564,-.105,.401,0)
    reach(1,.558,-.094,.333,0)
    reach(.6,.558,-.094,.318,0)
    reach(.45,.558,-.094,.318,.02)
    reach(.85,.45,-.094,.332,.022)
    carry(1,right.home,.035)
    print('ONCABINET',nav.pose(),objects.get_world_poses(),flush=True)
    save()
    print('DONE',flush=True)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
finally:app.close()
