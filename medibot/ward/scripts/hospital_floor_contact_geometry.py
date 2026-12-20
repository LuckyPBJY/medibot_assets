"""Distances between the actual open-ring and IV hook capsule collisions."""
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics

def capsule(prim,cache):
    shape=UsdGeom.Capsule(prim);T=np.array(cache.GetLocalToWorldTransform(prim)).T
    axis={'X':0,'Y':1,'Z':2}[shape.GetAxisAttr().Get()]
    half=T[:3,axis]*float(shape.GetHeightAttr().Get())/2
    radius=float(shape.GetRadiusAttr().Get())*max(np.linalg.norm(T[:3,i]) for i in range(3) if i!=axis)
    return T[:3,3]-half,T[:3,3]+half,radius

def segment_distance(a,b,c,d):
    u=b-a;v=d-c;w=a-c;aa=u@u;bb=u@v;cc=v@v;dd=u@w;ee=v@w;den=aa*cc-bb*bb
    t=np.clip((bb*ee-cc*dd)/den,0,1) if den>1e-20 else 0.
    s=np.clip((bb*t+ee)/cc,0,1);t=np.clip((bb*s-dd)/aa,0,1);s=np.clip((bb*t+ee)/cc,0,1)
    return np.linalg.norm((a+t*u)-(c+s*v))

def ring_hook_gap(stage,room,body_pose=None):
    cache=UsdGeom.XformCache();root=stage.GetPrimAtPath(room+'/ActiveInfusionBottle')
    rings=[capsule(p,cache) for p in Usd.PrimRange(root) if p.GetName().startswith('RingSegment_')]
    if body_pose is not None:
        delta=body_pose@np.linalg.inv(np.array(cache.GetLocalToWorldTransform(root)).T)
        rings=[(delta[:3,:3]@a+delta[:3,3],delta[:3,:3]@b+delta[:3,3],r) for a,b,r in rings]
    hooks=[capsule(p,cache) for p in Usd.PrimRange(stage.GetPrimAtPath(room+'/IV_curved_hook')) if p.IsA(UsdGeom.Capsule) and p.HasAPI(UsdPhysics.CollisionAPI)]
    return min(segment_distance(a,b,c,d)-r-s for a,b,r in rings for c,d,s in hooks)
