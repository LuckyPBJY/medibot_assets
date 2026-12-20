"""Inject XR-format packets through UDP→ROS→main IK→controllers→PhysX.

Requires launch_pico.py --mock-input. No direct arm/base commands are issued.
"""
from pathlib import Path
import copy,csv,json,math,socket,time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from medibot_lowlevel.model import Model,ARM_NAMES,MEDIBOT
from medibot_lowlevel.xr_protocol import PORT

class Probe(Node):
    def __init__(self):
        super().__init__('medibot_pico_validation');self.model=Model();self.state=None;self.truth=None;self.ik={};self.xr={};self.clock=0.;self.trace=[];self.phase='startup'
        self.create_subscription(JointState,'/joint_states',lambda m:setattr(self,'state',m),10)
        self.create_subscription(Odometry,'/medibot/ground_truth/odom',lambda m:setattr(self,'truth',m),10)
        self.create_subscription(String,'/medibot/teleop/ik_status',lambda m:setattr(self,'ik',json.loads(m.data)),10)
        self.create_subscription(String,'/medibot/teleop/xr_status',lambda m:setattr(self,'xr',json.loads(m.data)),10)
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'clock',m.clock.sec+m.clock.nanosec/1e9),10)
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.packet={'version':1,'buttons':[0]*8}
        for side in ARM_NAMES:self.packet[side]={'pose':[.2,1.,-.3,0.,0.,0.,1.],'axis':[0.,0.],'grip':0.,'trigger':0.}
    def q(self):return dict(zip(self.state.name,self.state.position))
    def tcp(self,side):return self.model.fk(self.q())[f'openarm_{side}_hand_tcp']
    def pump(self,seconds,send=True,wall=False,repeated=False):
        start=time.monotonic() if wall else self.clock;deadline=time.monotonic()+seconds*5+10;last=0
        if not repeated:self.frozen_stamp=None
        elif getattr(self,'frozen_stamp',None) is None:self.frozen_stamp=time.time_ns()
        while (time.monotonic() if wall else self.clock)-start<seconds:
            now=time.monotonic();assert now<deadline,'Simulation clock stopped'
            if send and now-last>=1/60:
                self.packet.update(sent_monotonic_s=now,device_timestamp_ns=self.frozen_stamp if repeated else time.time_ns())
                self.sock.sendto(json.dumps(self.packet).encode(),('127.0.0.1',PORT));last=now
            rclpy.spin_once(self,timeout_sec=.005)
            if self.state is not None:
                self.trace.append([now,self.clock,self.phase,*self.state.position])
    def ready(self):
        deadline=time.monotonic()+30
        while (self.state is None or self.truth is None or not self.ik.get('seeded')) and time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.1)
        assert self.state is not None and self.ik.get('seeded'),'Pico IK did not start'
    def run(self):
        self.ready();checks={}
        self.phase='no_input_hold';before=self.q();self.pump(.5,send=False)
        checks['startup_has_no_automatic_motion']=max(abs(self.q()[n]-before[n]) for names in ARM_NAMES.values() for n in names)<.003
        self.pump(.5);assert self.ik['input_fresh'] and self.xr['connected']
        self.phase='button_setup';self.packet['buttons'][0]=1;self.packet['buttons'][2]=1;self.pump(.15)
        self.packet['buttons']=[0]*8;self.pump(6.)
        checks['A_X_setup_moves_both_elbows']=all(self.q()[f'openarm_{s}_joint4']>1.8 for s in ARM_NAMES)
        self.phase='left_grip_follow';self.packet['left']['grip']=1.;self.pump(.5)
        left_before=self.tcp('left');right_before=np.array([self.q()[n] for n in ARM_NAMES['right']])
        self.packet['left']['pose'][1]+=.03;self.pump(2.)
        left_delta=self.tcp('left')[:3,3]-left_before[:3,3]
        checks['left_grip_enables_cartesian_follow']=bool(left_delta[2]>.015)
        checks['right_arm_holds_while_left_moves']=bool(np.max(np.abs(np.array([self.q()[n] for n in ARM_NAMES['right']])-right_before))<.01)
        self.phase='release_clutch';self.packet['left']['grip']=0.;self.pump(.5);hold=self.tcp('left')
        self.packet['left']['pose'][0]+=.1;self.pump(.7)
        checks['released_grip_disables_follow']=bool(np.linalg.norm(self.tcp('left')[:3,3]-hold[:3,3])<.005)
        self.phase='right_grip_follow';self.packet['right']['grip']=1.;self.pump(.5);right_before=self.tcp('right')
        self.packet['right']['pose'][1]+=.025
        angle=.08;self.packet['right']['pose'][3:]=[0.,math.sin(angle/2),0.,math.cos(angle/2)];self.pump(2.)
        right_after=self.tcp('right');right_delta=right_after[:3,3]-right_before[:3,3]
        rotation=right_after[:3,:3]@right_before[:3,:3].T
        right_angle=math.acos(float(np.clip((np.trace(rotation)-1)/2,-1,1)))
        checks['right_grip_enables_position_and_orientation_follow']=bool(right_delta[2]>.01 and right_angle>.04)
        self.packet['right']['grip']=0.
        self.phase='analog_grippers';self.packet['left']['trigger']=.5;self.packet['right']['trigger']=.8;self.pump(2.)
        fingers={s:self.q()[f'openarm_{s}_finger_joint1'] for s in ARM_NAMES}
        checks['independent_analog_triggers']=abs(fingers['left']-.022)<.002 and abs(fingers['right']-.0088)<.002
        self.phase='base_forward';start=self.truth.pose.pose.position.x;self.packet['left']['grip']=1.;self.packet['left']['axis'][1]=.5;self.pump(3.)
        forward=self.truth.pose.pose.position.x-start;checks['left_stick_base_forward']=forward>.08
        self.phase='source_timestamp_freeze';self.pump(1.2,wall=True,repeated=True)
        self.pump(.5,wall=True,repeated=True)
        wheel=max(abs(v) for n,v in zip(self.state.name,self.state.velocity) if n in self.model.wheel_names)
        checks['frozen_headset_timestamp_stops_base']=bool(wheel<.08 and not self.ik['input_fresh'] and not self.xr['connected'])
        held=self.q();self.pump(.5,wall=True,send=False)
        checks['lost_input_retains_gripper_position']=all(abs(self.q()[f'openarm_{s}_finger_joint1']-held[f'openarm_{s}_finger_joint1'])<.002 for s in ARM_NAMES)
        self.packet['left']['axis'][1]=0.;self.phase='reconnect';self.pump(.7)
        checks['reconnect_requires_grip_reengagement']=not self.ik['left_active'] and not self.ik['right_active']
        self.packet['left']['grip']=0.;self.pump(.4);self.packet['left']['grip']=1.;self.pump(.4)
        checks['release_and_repress_restores_follow']=bool(self.ik['left_active'])
        self.packet['left']['grip']=0.;self.pump(.2)
        self.phase='base_rotation';q=self.truth.pose.pose.orientation
        yaw0=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.packet['right']['axis'][0]=.5;self.pump(7.)
        q=self.truth.pose.pose.orientation;yaw1=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        yaw_delta=(yaw1-yaw0+math.pi)%(2*math.pi)-math.pi
        checks['right_stick_rotation_sign']=yaw_delta<-.15
        self.packet['right']['axis'][0]=0.;self.pump(1.)
        return {'checks':checks,'passed':bool(all(checks.values())),'left_tcp_delta_m':left_delta.tolist(),
            'right_tcp_delta_m':right_delta.tolist(),'right_rotation_rad':right_angle,'gripper_positions_m':fingers,
            'forward_displacement_m':forward,'yaw_change_rad':yaw_delta,'source_freeze_wheel_speed_rad_s':wheel,
            'input':'synthetic XR packets through production UDP/ROS bridge; no direct joint or cmd_vel injection',
            'physical_pico_tested':False,'solver':'pinned main Placo with current physical URDF'}

def main():
    rclpy.init();node=Probe();out=MEDIBOT/'analysis/sim2real/pico';out.mkdir(parents=True,exist_ok=True)
    try:
        result=node.run();(out/'pico_validation.json').write_text(json.dumps(result,indent=2));print('PICO_VALIDATION',json.dumps(result),flush=True)
        assert result['passed'],result
    finally:
        with (out/'pico_trace.csv').open('w') as stream:
            writer=csv.writer(stream);writer.writerow(['wall_monotonic_s','sim_time_s','phase',*(node.state.name if node.state else [])]);writer.writerows(node.trace)
        node.sock.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
