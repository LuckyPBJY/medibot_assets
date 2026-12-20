"""Closed-loop driving between corridor, ward entrance and cabinet."""
import numpy as np
from scipy.spatial.transform import Rotation
from medibot_lowlevel.chassis import wrap

class Navigator:
    def __init__(self,r,step):
        self.r=r
        self.step=step

    def pose(self):
        p,o=self.r.robot.get_world_poses()
        return np.r_[p[0,:2],Rotation.from_quat(o[0,[1,2,3,0]]).as_euler('xyz')[2]]

    def move(self,axis,dest,heading=0.,limit=.75):
        start=self.pose()
        vel=0.
        spin=axis==2
        unit=np.array([np.cos(heading),np.sin(heading)])
        normal=np.array([-unit[1],unit[0]])
        steer=self.r.robot.get_joint_positions()[0,self.r.steer_i]
        for i in range(1800):
            current=self.pose()
            err=wrap(dest-current[2]) if spin else (dest-current[axis])*np.sign(unit[axis])
            accel=1.1 if spin else .6
            speed=np.sign(err)*min(limit,np.sqrt(abs(err)*1.4*accel),abs(err)*3)
            if abs(err)<.002 and abs(vel)<.01:break
            vel+=np.clip(speed-vel,-accel*.02,accel*.02)
            lat=normal@(current[:2]-start[:2])
            correction=wrap(heading-current[2])*3-np.sign(vel)*lat*1.4
            twist=[0.,0.,vel] if spin else [vel,0.,np.clip(correction,-abs(vel),abs(vel))]
            steer,speeds=self.r.base.kinematics.inverse(twist,self.r.robot.get_joint_positions()[0,self.r.steer_i])
            if i==0:
                for _ in range(160):self.step(steer,np.zeros(4))
            for _ in range(8):self.step(steer,speeds)
            if i%100==0:print('DRIVE',self.pose().round(3),flush=True)
        else:raise RuntimeError(f'No arrival {axis} {dest} at {self.pose()}')
        for _ in range(90):self.step(steer,np.zeros(4))
        print('ARRIVED',axis,dest,self.pose().round(4),flush=True)

    def travel(self,room):
        sign=1 if room<=2 else -1
        x=[-5.35,1.65,-1.65,5.35][room-1]
        north=sign*np.pi/2
        self.move(1,0,np.pi/2)
        self.move(2,np.pi)
        self.move(0,x,np.pi,1.05)
        self.move(2,north)
        self.move(1,sign*3.25,north)
        self.move(2,0 if sign==1 else np.pi)
        self.move(0,x+sign*4.27,0 if sign==1 else np.pi,.75)
        self.move(2,north)
