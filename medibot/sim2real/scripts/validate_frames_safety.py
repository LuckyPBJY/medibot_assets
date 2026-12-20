"""Check TF ownership, actual-state authority, pause and software emergency stop."""
from pathlib import Path
import json,math,time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from controller_manager_msgs.srv import ListControllers
from medibot_lowlevel.model import Model,MEDIBOT

class Check(Node):
    def __init__(self):
        super().__init__('medibot_frames_safety_check');self.model=Model();self.state=None;self.sim_time=0.
        self.status={}
        self.create_subscription(String,'/medibot/status',lambda m:setattr(self,'status',json.loads(m.data)),10)
        self.create_subscription(JointState,'/joint_states',lambda m:setattr(self,'state',m),10)
        self.diagnostic_state=None
        self.create_subscription(JointState,'/medibot/test/joint_states',lambda m:setattr(self,'diagnostic_state',m),10)
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'sim_time',m.clock.sec+m.clock.nanosec*1e-9),10)
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self)
        self.base_pub=self.create_publisher(Twist,'/cmd_vel',10)
    def pump(self,seconds,vx=None):
        deadline=time.monotonic()+seconds;last=0.
        while time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.005)
            if vx is not None and time.monotonic()-last>.03:
                msg=Twist();msg.linear.x=float(vx);self.base_pub.publish(msg);last=time.monotonic()
    def service(self,name,value):
        client=self.create_client(SetBool,name);assert client.wait_for_service(timeout_sec=5)
        future=client.call_async(SetBool.Request(data=value));deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.01)
        assert future.done() and future.result().success
        self.destroy_client(client)
    def wheel_speed(self):
        values=dict(zip(self.state.name,self.state.velocity));return max(abs(values[n]) for n in self.model.wheel_names)

def rotation(q):
    x,y,z,w=q;n=np.linalg.norm(q);x,y,z,w=np.array([x,y,z,w])/n
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def main():
    rclpy.init();node=Check();result={}
    try:
        deadline=time.monotonic()+90
        while node.state is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        assert node.state is not None
        deadline=time.monotonic()+30
        while node.status.get('cmd_vel_publishers')!=1 and time.monotonic()<deadline:node.pump(.1)
        assert node.status.get('cmd_vel_publishers')==1,'Backend sees conflicting command sources'
        node.pump(3,vx=0)
        actual=node.model.fk(dict(zip(node.state.name,node.state.position)));errors={}
        for side in ['left','right']:
            name=f'openarm_{side}_hand_tcp';t=node.tf_buffer.lookup_transform('base_link',name,Time()).transform
            pos=np.array([t.translation.x,t.translation.y,t.translation.z])
            rot=rotation([t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w])
            errors[name]={'position_error_m':float(np.linalg.norm(pos-actual[name][:3,3])),
                'rotation_matrix_error':float(np.linalg.norm(rot-actual[name][:3,:3]))}
        for parent,child in [('world','odom'),('odom','base_link'),('sim_world','ground_truth_base_link')]:
            node.tf_buffer.lookup_transform(parent,child,Time())
        joint_publishers=node.count_publishers('/joint_states');command_publishers=node.count_publishers('/medibot/sim/joint_commands')
        node.service('/medibot/sim/pause',True);node.pump(.2);clock=node.sim_time;q=np.array(node.state.position)
        node.pump(.4);pause_ok=abs(node.sim_time-clock)<1e-9 and np.max(np.abs(np.array(node.state.position)-q))<1e-7
        node.service('/medibot/sim/pause',False);node.pump(.5,vx=0);resume_ok=node.sim_time>clock
        # The preceding base test ends in lateral steering. Wait for verified
        # forward rolling before testing the stop, rather than assuming a fixed
        # wall-time delay is enough for a loaded 90-degree steering transition.
        drive_deadline=time.monotonic()+15
        while node.wheel_speed()<.15 and time.monotonic()<drive_deadline:node.pump(.2,vx=.04)
        before_stop=node.wheel_speed()
        node.service('/medibot/sim/emergency_stop',True);node.pump(.8,vx=.04);stopped=node.wheel_speed()
        node.pump(.2,vx=0);node.service('/medibot/sim/emergency_stop',False);node.pump(.5,vx=0)
        assert node.diagnostic_state is not None,'Enable --test-faults for feedback-loss verification'
        arm_pub=node.create_publisher(Float64MultiArray,'/left_forward_position_controller/commands',10)
        deadline=time.monotonic()+5
        while arm_pub.get_subscription_count()<1 and time.monotonic()<deadline:node.pump(.05)
        q=dict(zip(node.diagnostic_state.name,node.diagnostic_state.position))
        target=[q[f'openarm_left_joint{i}'] for i in range(1,8)];target[0]+=1.
        arm_pub.publish(Float64MultiArray(data=target));node.pump(.2)
        node.service('/medibot/test/feedback_enabled',False);node.pump(1.2)
        held=dict(zip(node.diagnostic_state.name,node.diagnostic_state.position))['openarm_left_joint1']
        start=node.sim_time
        while node.sim_time-start<.3:node.pump(.05)
        after=dict(zip(node.diagnostic_state.name,node.diagnostic_state.position))['openarm_left_joint1']
        client=node.create_client(ListControllers,'/controller_manager/list_controllers')
        assert client.wait_for_service(timeout_sec=5)
        future=client.call_async(ListControllers.Request());deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
        assert future.done();controllers={c.name:c.state for c in future.result().controller}
        deactivated=all(controllers.get(s+'_forward_position_controller')!='active' for s in ['left','right'])
        feedback_loss_passed=bool(deactivated and node.status['arm_hardware_command_timeout'] and abs(after-held)<.02 and abs(after-target[0])>.1)
        result={'actual_tf_vs_urdf_errors':errors,'joint_state_publishers':joint_publishers,
            'hardware_command_publishers':command_publishers,'world_odom_base_and_independent_truth_frames_present':True,
            'pause_freezes_clock_and_joint_state':bool(pause_ok),'resume_advances_clock':bool(resume_ok),
            'moving_max_wheel_speed_rad_s':before_stop,'emergency_max_wheel_speed_rad_s':stopped,
            'emergency_stop_blocks_live_nonzero_cmd_vel':bool(before_stop>.1 and stopped<.08),
            'feedback_loss':{'controllers_after_loss':controllers,'arm_command_timeout':node.status['arm_hardware_command_timeout'],
                'held_joint1_rad':held,'joint1_after_hold_rad':after,'unreached_original_target_rad':target[0],'passed':feedback_loss_passed},
            'passed':bool(all(e['position_error_m']<.002 and e['rotation_matrix_error']<.005 for e in errors.values())
                and joint_publishers==1 and command_publishers==1 and pause_ok and resume_ok and before_stop>.1 and stopped<.08 and feedback_loss_passed)}
        (MEDIBOT/'analysis/sim2real/frames_safety_validation.json').write_text(json.dumps(result,indent=2))
        print('FRAMES_SAFETY_VALIDATION',json.dumps(result),flush=True);assert result['passed'],result
    finally:
        node.base_pub.publish(Twist());node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
