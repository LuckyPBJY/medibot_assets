"""ROS/PhysX backend smoke test before controller-manager integration.

This intentionally tests only the transport/physics backend, not ros2_control.
Run using Humble Python (humble_exec.py or bundled_ros_exec.py).
"""
from pathlib import Path
import json,math,time,sys
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool
from medibot_lowlevel.model import Model,CONTROLLED_ARM_NAMES,MEDIBOT

class Probe(Node):
    def __init__(self):
        super().__init__('medibot_backend_probe');self.model=Model();self.state=None;self.truth=None;self.odom=None;self.clock=0.;self.samples=[]
        self.create_subscription(JointState,'/joint_states',lambda m:setattr(self,'state',m),10)
        self.create_subscription(Odometry,'/medibot/ground_truth/odom',lambda m:setattr(self,'truth',m),10)
        self.create_subscription(Odometry,'/odom',lambda m:setattr(self,'odom',m),10)
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'clock',m.clock.sec+m.clock.nanosec*1e-9),10)
        self.base=self.create_publisher(Twist,'/cmd_vel',10)
        self.arm=self.create_publisher(JointState,'/medibot/sim/joint_commands',10)
    def pump(self,seconds,base=None,arm=None):
        end=time.monotonic()+seconds;last=0.
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.005)
            now=time.monotonic()
            if now-last>.03:
                if base is not None:self.base.publish(base)
                if arm is not None:arm.header.stamp=self.get_clock().now().to_msg();self.arm.publish(arm)
                last=now
    def position(self):
        p=self.truth.pose.pose.position;return np.array([p.x,p.y,p.z])
    def state_dict(self):return dict(zip(self.state.name,self.state.position))
    def pause(self,value):
        client=self.create_client(SetBool,'/medibot/sim/pause');assert client.wait_for_service(timeout_sec=5)
        future=client.call_async(SetBool.Request(data=value));end=time.monotonic()+5
        while not future.done() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.02)
        assert future.done() and future.result().success

def main():
    rclpy.init();node=Probe();out=MEDIBOT/'analysis/sim2real/backend_validation.json'
    try:
        deadline=time.monotonic()+60
        while (node.state is None or node.truth is None or node.odom is None) and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        assert node.state is not None and node.truth is not None and node.odom is not None
        assert set(node.state.name)==set(node.model.moving)
        node.pump(1)
        initial=node.position();msg=Twist();msg.linear.x=.06;node.pump(3,base=msg)
        moved=node.position();node.pump(1)  # no heartbeat: verify watchdog-driven stop.
        vel=dict(zip(node.state.name,node.state.velocity));wheel_speed=max(abs(vel[n]) for n in node.model.wheel_names)
        start=node.state_dict();command=JointState();command.name=list(CONTROLLED_ARM_NAMES)
        command.position=[float(np.clip(start[n],node.model.joints[n].lower,min(node.model.joints[n].upper,.044) if 'finger' in n else node.model.joints[n].upper)) for n in command.name]
        i=command.name.index('openarm_left_joint1');command.position[i]+=.10
        node.pump(3,arm=command);joint_change=node.state_dict()['openarm_left_joint1']-start['openarm_left_joint1']
        node.pause(True);node.pump(.15);clock=node.clock;q=node.state_dict();node.pump(.3)
        paused=abs(node.clock-clock)<1e-9 and max(abs(node.state_dict()[n]-q[n]) for n in q)<1e-7
        node.pause(False);node.pump(.3);resumed=node.clock>clock
        result={'scope':'Direct backend wire probe; excludes ros2_control controllers and Action semantics.',
            'actual_26_joint_states_received':True,'forward_truth_delta_m':(moved-initial).tolist(),
            'post_timeout_max_wheel_speed_rad_s':wheel_speed,'left_joint1_actual_change_rad':joint_change,
            'pause_freezes_clock_and_state':paused,'resume_advances_clock':resumed,
            'passed':bool(moved[0]-initial[0]>.06 and wheel_speed<.08 and joint_change>.03 and paused and resumed)}
        out.write_text(json.dumps(result,indent=2));print('BACKEND_PROBE',json.dumps(result),flush=True)
        assert result['passed'],result
    finally:
        node.base.publish(Twist());node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
