"""Fingertip IK with explicit wrist orientation and joint bounds."""
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares
from medibot_lowlevel.model import ARM_NAMES,Model

def down(pitch=0,yaw=0,roll=0):
    return R.from_euler('ZYX',[yaw,-pitch,roll],degrees=True).as_matrix() @ np.diag([1,-1,-1])

class Arm:
    def __init__(self,m,side='left'):
        names=ARM_NAMES[side]
        self.home=np.array([0.,0,0,np.pi/2,0,0,0])
        self.limits=np.array([(m.joints[n].lower,m.joints[n].upper) for n in names]).T
        parent={j.child:j for j in m.joints.values()}
        link=f'openarm_{side}_hand'
        self.chain=[]
        while link in parent:
            j=parent[link]
            t=np.eye(4)
            t[:3,3]=j.xyz
            t[:3,:3]=R.from_euler('xyz',j.rpy).as_matrix()
            self.chain.insert(0,(t,names.index(j.name) if j.name in names else None,np.array(j.axis)))
            link=j.parent
    def fk(self,q):
        t=np.eye(4)
        for u,i,axis in self.chain:
            t=t@u
            if i is not None:
                t[:3,:3]=t[:3,:3]@R.from_rotvec(axis*q[i]).as_matrix()
        t[:3,3]+=.08604*t[:3,2]
        return t
    def solve(self,pos,rot,seed=None,verbose=False):
        if seed is None:seed=self.home
        seed=np.clip(np.asarray(seed,float),*self.limits)
        def error(q):
            t=self.fk(q)
            return np.r_[10*(t[:3,3]-pos),R.from_matrix(t[:3,:3].T@rot).as_rotvec(),.006*(q-seed)]
        q=least_squares(error,seed,bounds=self.limits,max_nfev=80).x
        err=np.linalg.norm(error(q)[:6])
        if verbose or err>.008:print('IK',np.round(pos,3),round(err,4),q.round(3),flush=True)
        return q
