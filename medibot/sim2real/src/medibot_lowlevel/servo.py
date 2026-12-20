"""Position-command validation and bounded target motion before physical drives."""
import math
import numpy as np
from .model import ARM_NAMES,FINGER_NAMES,CONTROLLED_ARM_NAMES

class ArmTargets:
    def __init__(self,model):
        self.model=model;self.cfg=model.config;self.target={};self.position={};self.velocity={}
        self.last_received=-math.inf
    def seed(self,measured):
        self.position={n:float(measured[n]) for n in CONTROLLED_ARM_NAMES}
        self.target=self.position.copy();self.velocity={n:0. for n in CONTROLLED_ARM_NAMES}
        self.last_received=-math.inf
    def freeze(self,measured=None):
        # At higher main-matched speeds the applied arm target may be well
        # ahead of the physical arm. Stop that pursuit using measured posture;
        # retain gripper preload so a blocked finger does not release the object.
        if measured is not None:
            for names in ARM_NAMES.values():
                for name in names:self.position[name]=float(measured[name])
        self.target=self.position.copy()
        self.velocity={n:0. for n in CONTROLLED_ARM_NAMES}
    def command(self,names,values,now):
        # Validate atomically. A malformed packet never partially updates an arm.
        result=self.model.validate_position_command(names,values)
        if set(result)!=set(CONTROLLED_ARM_NAMES):raise ValueError('Hardware packet must contain all 16 independent arm/gripper joints')
        self.target.update(result);self.last_received=float(now)
    def step(self,dt):
        if self.cfg['arms'].get('target_policy')=='main_direct':
            # main's hardware write() forwards position targets directly to MIT.
            # Teleop owns its 3 rad/s slew; a second backend filter changes the
            # command seen by the motor and is therefore not main-compatible.
            self.position=self.target.copy();self.velocity={n:0. for n in CONTROLLED_ARM_NAMES}
            return self.position.copy()
        for name in CONTROLLED_ARM_NAMES:
            difference=self.target[name]-self.position[name]
            if name in FINGER_NAMES.values():
                v=np.clip(difference/dt,-self.cfg['gripper']['max_velocity_m_s'],self.cfg['gripper']['max_velocity_m_s'])
            else:
                vmax=self.cfg['arms']['max_velocity_rad_s'];amax=self.cfg['arms']['max_acceleration_rad_s2']
                if amax is None:v=float(np.clip(difference/dt,-vmax,vmax))
                else:
                    wanted=math.copysign(min(vmax,math.sqrt(2*amax*abs(difference))),difference) if difference else 0.
                    v=self.velocity[name]+float(np.clip(wanted-self.velocity[name],-amax*dt,amax*dt))
            step=float(v)*dt
            if abs(step)>abs(difference) and step*difference>=0:step=difference;v=0.
            self.position[name]+=step;self.velocity[name]=float(v)
        return self.position.copy()
