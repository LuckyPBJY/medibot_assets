"""Check actual open-ring clearance, threading and retention on the free hook."""
import os,sys,json,cv2
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
import isaacsim
from pxr import Usd,UsdGeom,UsdPhysics
root=Path(__file__).resolve().parents[2]
out=root/'analysis/delivery'
sys.path.insert(0,str(root/'ward/scripts'))
from hospital_floor_contact_geometry import capsule
stage=Usd.Stage.Open(str(root/'ward/hospital_floor.usdc'))
cache=UsdGeom.XformCache()
def segments(path):
    prim=stage.GetPrimAtPath(path)
    return [capsule(p,cache) for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Capsule) and p.HasAPI(UsdPhysics.CollisionAPI)]
from fleet_routes import room_transform
ward=int(sys.argv[1]) if len(sys.argv)>1 else 1
hooks=segments(f'/World/Ward_{ward:02d}/IV_curved_hook_001')
path='/World/Pharmacy/Stock/Cabinet_medicine_bottle_L0_0_body/Body'
rings=segments(path)
t=np.linalg.inv(np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T)
sys.path.insert(0,str(root/'sim2real/src'))
from delivery_ik import Arm,Model
arm=Arm(Model())
states=room_transform(np.load(out/'hung.npy')[864:],ward)
tips=np.array([arm.fk(row[15:29:2])[:3,3] for row in states])
trace=np.column_stack([np.arange(len(states))/30,states[:,36:39],states[:,46:50],states[:,29],tips])
rot=Rotation.from_quat(trace[:,[5,6,7,4]]).as_matrix()
xyz=trace[:,1:4]
def motion(index):
    local=np.array([t[:3,:3]@p[index]+t[:3,3] for p in rings])
    return ((rot@local.T).transpose(0,2,1)+xyz[:,None,:])[:,:,None,:]
a,b=motion(0),motion(1)
c,d=[np.array([p[i] for p in hooks])[None,None,:,:] for i in [0,1]]
def dot(x,y):return (x*y).sum(-1,keepdims=True)
u,v,w=b-a,d-c,a-c
aa,bb,cc,dd,ee=dot(u,u),dot(u,v),dot(v,v),dot(u,w),dot(v,w)
s=np.clip((bb*ee-cc*dd)/np.maximum(aa*cc-bb*bb,1.e-25),0,1)
h=np.clip((bb*s+ee)/cc,0,1)
s=np.clip((bb*h-dd)/aa,0,1)
gap=np.linalg.norm(w+s*u-h*v,axis=-1).min((1,2))-rings[0][2]-hooks[0][2]
center=xyz-.07*rot[:,:,2]
normal=rot[:,None,:,1]
t0=dot(c-center[:,None,None,:],normal[:,None,:,:])
t1=dot(d-center[:,None,None,:],normal[:,None,:,:])
alpha=t0/np.where(abs(t0-t1)>1e-12,t0-t1,1.e-12)
radius=np.linalg.norm(c+alpha*v-center[:,None,None,:],axis=-1)
threaded=(((alpha[...,0]>=0)&(alpha[...,0]<=1))&(radius<.012)).any((1,2))
tail=trace[:,0]>=6.4
stats=dict(first_threaded_s=float(trace[np.argmax(threaded),0]),min_gap_mm=1000*gap.min(),
           final_gap_mm=1000*gap[-1],last_height_m=xyz[-1,2],height_range_mm=1000*np.ptp(xyz[tail,2]),
           hold_s=trace[-1,0]-6.4,withdrawal_mm=1000*(trace[144,9]-trace[-1,9]))
checks=dict(initially_free=not threaded[0],inserted_and_retained=threaded[tail].all(),
            contact=abs(gap[-1])<.0005,penetration_below_half_mm=gap.min()>-.0005,
            stable=stats['height_range_mm']<1 and abs(stats['last_height_m']-.8443)<.002,
            released=trace[tail,8].min()>.039 and stats['withdrawal_mm']>110)
report=dict(stats=stats,checks={k:bool(v) for k,v in checks.items()},sample_hz=30)
print(report)
(out/('delivery_hook_checks.json' if ward==1 else f'ward{ward}_hook_checks.json')).write_text(json.dumps(report,indent=2))
assert all(checks.values())
