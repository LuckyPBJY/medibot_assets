"""Four-wheel steer/drive kinematics and feedback-only planar wheel odometry.

Body convention: +X forward, +Y left, +Z up. In this URDF steering rotates
about -Z, while positive wheel velocity about +Y drives forwards.
"""
import math
import numpy as np

def wrap(angle):return (angle+math.pi)%(2*math.pi)-math.pi

class RangerKinematics:
    def __init__(self,model):
        self.model=model;self.cfg=model.config['base'];self.xy=model.wheel_xy.copy();self.radius=model.wheel_radius
        # Keep CAD geometry untouched; use the same nominal model as main's
        # driver for wheel commands and odometry, including its 364 mm track.
        self.xy[:,0]=np.sign(self.xy[:,0])*self.cfg['hardware_driver_wheelbase_m']/2
        self.xy[:,1]=np.sign(self.xy[:,1])*self.cfg['hardware_driver_track_m']/2

    def interpret(self,twist):
        v=np.asarray(twist,dtype=float).copy()
        if v.shape!=(3,) or not np.isfinite(v).all():raise ValueError('Expected finite vx, vy, wz')
        norm=np.linalg.norm(v[:2]);maximum=self.cfg['max_linear_speed_m_s']
        if norm>maximum:v[:2]*=maximum/norm
        v[2]=np.clip(v[2],-self.cfg['max_angular_speed_rad_s'],self.cfg['max_angular_speed_rad_s'])
        mode='holonomic'
        if self.cfg['twist_policy']=='ranger_main':
            # Match the main driver mode selection: lateral commands select parallel
            # steering (yaw ignored); tight-radius turns select spin (vx ignored).
            if abs(v[1])>1e-8:
                v[2]=0.;mode='parallel'
                direction=-1. if v[0]<0 else 1.
                phi=math.atan2(direction*v[1],direction*v[0])
                phi=float(np.clip(phi,-self.cfg['driver_max_parallel_steer_rad'],self.cfg['driver_max_parallel_steer_rad']))
                v[:2]=direction*np.linalg.norm(v[:2])*np.array([math.cos(phi),math.sin(phi)])
            elif abs(v[2])>1e-8 and abs(v[0]/v[2])<self.cfg['driver_min_turn_radius_m']:
                v[0]=0.;mode='spin'
            else:
                mode='dual_ackermann'
                if abs(v[0])>1e-8:
                    max_yaw=abs(v[0])*2*math.tan(self.cfg['driver_max_steer_rad'])/self.cfg['hardware_driver_wheelbase_m']
                    v[2]=float(np.clip(v[2],-max_yaw,max_yaw))
        return v,mode

    def inverse(self,twist,current_steering):
        vx,vy,wz=map(float,twist)
        current=np.asarray(current_steering,dtype=float)
        if current.shape!=(4,) or not np.isfinite(current).all():raise ValueError('Invalid steering feedback')
        steering=current.copy();speeds=np.zeros(4)
        for i,(x,y) in enumerate(self.xy):
            wx,wy=vx-wz*y,vy+wz*x
            speed=math.hypot(wx,wy)
            if speed<1e-9:continue  # zero commands stop wheels without snapping steering.
            heading=math.atan2(wy,wx);joint=self.model.joints[self.model.steering_names[i]]
            candidates=[]
            for k in range(-2,3):
                angle=-(heading+k*math.pi)
                if joint.lower<=angle<=joint.upper:
                    candidates.append((abs(angle-current[i]),angle,(-1 if k%2 else 1)*speed/self.radius))
            if not candidates:raise ValueError('Unreachable steering direction')
            _,steering[i],speeds[i]=min(candidates)
        return steering,speeds

    def forward(self,steering,wheel_speeds):
        angles=-np.asarray(steering,dtype=float);speeds=np.asarray(wheel_speeds,dtype=float)*self.radius
        if angles.shape!=(4,) or speeds.shape!=(4,) or not np.isfinite(np.r_[angles,speeds]).all():
            raise ValueError('Invalid wheel feedback')
        # Fit all rolling and lateral no-slip equations; slip appears as residual.
        A=[];b=[]
        for (x,y),angle,speed in zip(self.xy,angles,speeds):
            c,s=math.cos(angle),math.sin(angle)
            A.extend(((c,s,-c*y+s*x),(-s,c,s*y+c*x)))
            b.extend((speed,0.))
        A=np.asarray(A);b=np.asarray(b);velocity=np.linalg.lstsq(A,b,rcond=None)[0]
        residual=float(np.sqrt(np.mean((A@velocity-b)**2)))
        return velocity,residual

class WheelOdometry:
    def __init__(self,kinematics):self.kinematics=kinematics;self.pose=np.zeros(3);self.residual=0.
    def reset(self):self.pose[:]=0.;self.residual=0.
    def update(self,steering,wheel_speeds,dt):
        if not 0<dt<=.1:raise ValueError('Invalid odometry time step')
        velocity,self.residual=self.kinematics.forward(steering,wheel_speeds)
        vx,vy,wz=velocity;theta=self.pose[2]
        if abs(wz)>1e-9:
            d=wz*dt;a=math.sin(d)/wz;b=(1-math.cos(d))/wz
            dx=a*vx-b*vy;dy=b*vx+a*vy
        else:dx,dy=vx*dt,vy*dt
        self.pose[:2]+=np.array([math.cos(theta)*dx-math.sin(theta)*dy,math.sin(theta)*dx+math.cos(theta)*dy])
        self.pose[2]=wrap(theta+wz*dt)
        return self.pose.copy(),velocity

class BaseController:
    def __init__(self,model):
        self.model=model;self.cfg=model.config['base'];self.kinematics=RangerKinematics(model)
        self.request=np.zeros(3);self.velocity=np.zeros(3);self.last_received=-math.inf;self.previous_targets=None
        self.mode='stopped';self.timed_out=True
    def command(self,twist,now):
        request,mode=self.kinematics.interpret(twist)
        self.request=request;self.mode=mode;self.last_received=float(now)
    def reset(self):
        self.request[:]=0.;self.velocity[:]=0.;self.last_received=-math.inf;self.previous_targets=None
    def step(self,steering,dt,now):
        self.timed_out=now-self.last_received>self.cfg['command_timeout_s']
        target=np.zeros(3) if self.timed_out else self.request
        delta=target-self.velocity
        linear=np.linalg.norm(delta[:2]);acceleration=self.cfg['max_linear_acceleration_m_s2']
        if acceleration is not None:
            limit=acceleration*dt
            if linear>limit:delta[:2]*=limit/linear
        acceleration=self.cfg['max_angular_acceleration_rad_s2']
        if acceleration is not None:delta[2]=np.clip(delta[2],-acceleration*dt,acceleration*dt)
        self.velocity+=delta
        desired,speeds=self.kinematics.inverse(self.velocity,steering)
        previous=np.asarray(steering) if self.previous_targets is None else self.previous_targets
        rate=self.cfg['steering_velocity_rad_s']
        if rate is None:rate=min(self.model.joints[n].velocity for n in self.model.steering_names)
        step=rate*dt
        targets=previous+np.clip(desired-previous,-step,step)
        error=np.abs(desired-steering)
        # Prevent sideways scrub while the wheel is far from its requested heading.
        if self.cfg['alignment_stop_rad'] is not None:
            gate=np.clip(1-error/self.cfg['alignment_stop_rad'],0,1)
            speeds*=gate
        if self.timed_out:speeds[:]=0. # deterministic zero velocity target after watchdog.
        self.previous_targets=targets.copy()
        return targets,speeds
