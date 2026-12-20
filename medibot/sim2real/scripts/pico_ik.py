"""Adapt pinned main Placo teleop to the physical Medibot URDF and input loss."""
from pathlib import Path
import copy,importlib.util,json,sys,tempfile,time,types
import xml.etree.ElementTree as ET
import numpy as np
import placo
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from medibot_lowlevel.model import Model,ARM_NAMES

HERE=Path(__file__).resolve().parents[1];REF=HERE/'reference/main'

def load_file(name,path):
    spec=importlib.util.spec_from_file_location(name,path);module=importlib.util.module_from_spec(spec)
    sys.modules[name]=module;spec.loader.exec_module(module);return module

def build_ik_urdf():
    root=copy.deepcopy(Model().root);arms=set(ARM_NAMES['left']+ARM_NAMES['right'])
    for link in root.findall('link'):
        for kind in ['visual','collision']:
            for item in link.findall(kind):link.remove(item)
    for joint in root.findall('joint'):
        if joint.get('name') not in arms:
            joint.set('type','fixed')
            for kind in ['mimic','limit','axis','dynamics']:
                for item in joint.findall(kind):joint.remove(item)
    for node in root.findall('ros2_control'):root.remove(node)
    with tempfile.NamedTemporaryFile(suffix='.urdf',delete=False) as output:
        output.write(ET.tostring(root));return output.name

package=types.ModuleType('openarm_vr_ik_teleop');package.__path__=[];sys.modules[package.__name__]=package
load_file(package.__name__+'.geometry_utils',REF/'geometry_utils.py')
utils=types.ModuleType(package.__name__+'.urdf_utils')
utils.build_openarm_urdf_path=build_ik_urdf
utils.LEFT_ARM_JOINT_NAMES=ARM_NAMES['left'];utils.RIGHT_ARM_JOINT_NAMES=ARM_NAMES['right']
temporary=build_ik_urdf()
try:
    probe=placo.RobotWrapper(temporary)
    utils.LEFT_ARM_Q_SLICE=np.array([probe.get_joint_offset(n) for n in ARM_NAMES['left']])
    utils.RIGHT_ARM_Q_SLICE=np.array([probe.get_joint_offset(n) for n in ARM_NAMES['right']])
finally:Path(temporary).unlink()
sys.modules[utils.__name__]=utils
main=load_file('medibot_main_ik',REF/'ik_teleop_node.py')

class PicoIK(main.IkTeleopNode):
    def __init__(self):
        self.model=Model();self.received={};self.joint_received=-float('inf');self.was_fresh=False
        self.release_seen={'left':False,'right':False}
        super().__init__()
        self.status_pub=self.create_publisher(String,'/medibot/teleop/ik_status',10)
        self.create_timer(.1,self.report)
        self.create_service(Trigger,'/medibot/teleop/reseed',self.reseed)
        self.get_logger().info('PICO_IK_READY: simulation adapter holds startup pose; press X/A for setup; reconnect requires grip release')
    def _now(self):
        # Homing and slew limits share simulated time, including slow rendering.
        return self.get_clock().now().nanoseconds/1e9
    def reseed(self,request,response):
        if self.joint_state is None or time.monotonic()-self.joint_received>.3:
            response.success=False;response.message='No fresh physical joint feedback';return response
        for side in ARM_NAMES:
            q=self._arm_q_from_joint_states(side)
            if side=='left':self._last_cmd_left=q.copy()
            else:self._last_cmd_right=q.copy()
            self._set_arm_q(side,q)
        self.robot.update_kinematics();self._home_left=None;self._home_right=None
        self.active_left=False;self.active_right=False
        self.ref_left=None;self.ref_right=None;self.ref_ctrl_left=None;self.ref_ctrl_right=None
        self._filt_left_pose=None;self._filt_right_pose=None
        self.release_seen={'left':False,'right':False}
        response.success=True;response.message='IK reseeded from measured pose; release grips before engaging';return response
    def _grip_wants(self,side,homing):
        return self.release_seen[side] and super()._grip_wants(side,homing)
    def _start_hands_up(self,side,reason=''):
        # Explicit X/A starts setup; merely launching/connecting never moves arms.
        if reason=='startup':return
        if not self.fresh():return
        super()._start_hands_up(side,reason)
    def _cb_joint_states(self,msg):
        states=dict(zip(msg.name,msg.position))
        if not all(n in states and np.isfinite(states[n]) for names in ARM_NAMES.values() for n in names):return
        self.joint_received=time.monotonic();super()._cb_joint_states(msg)
    def _cb_left_pose(self,msg):
        self.received['left_pose']=time.monotonic();super()._cb_left_pose(msg)
    def _cb_right_pose(self,msg):
        self.received['right_pose']=time.monotonic();super()._cb_right_pose(msg)
    def _cb_left_grip(self,msg):
        self.received['left_grip']=time.monotonic();super()._cb_left_grip(msg)
    def _cb_right_grip(self,msg):
        self.received['right_grip']=time.monotonic();super()._cb_right_grip(msg)
    def _cb_left_gripper(self,msg):
        self.received['left_trigger']=time.monotonic();super()._cb_left_gripper(msg)
    def _cb_right_gripper(self,msg):
        self.received['right_trigger']=time.monotonic();super()._cb_right_gripper(msg)
    def fresh(self):
        now=time.monotonic()
        return len(self.received)==6 and all(now-t<=.3 for t in self.received.values()) and now-self.joint_received<=.3
    def _publish_arm_cmd(self,side,q):
        q=np.asarray(q,dtype=float)
        if not np.all(np.isfinite(q)):return
        joints=[self.model.joints[n] for n in ARM_NAMES[side]]
        q=np.clip(q,[j.lower for j in joints],[j.upper for j in joints])
        super()._publish_arm_cmd(side,q)
    def _publish_tcp_target(self,side,T_link7):
        # Main's fixed 180.1 mm TCP assumption differs from the current model.
        frames=self.model.fk({});link=f'openarm_{side}_link7';tcp=f'openarm_{side}_hand_tcp'
        transform=np.linalg.inv(frames[link])@frames[tcp]
        target=np.asarray(T_link7)@transform;w,x,y,z=main.quat_from_rot(target[:3,:3])
        msg=PoseStamped();msg.header.frame_id='base_link';msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,target[:3,3])
        msg.pose.orientation.w,msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z=map(float,[w,x,y,z])
        (self.pub_left_tcp if side=='left' else self.pub_right_tcp).publish(msg)
    def _timer_callback(self):
        fresh=self.fresh()
        if not fresh:
            self._home_left=None;self._home_right=None
            self.active_left=False;self.active_right=False
            self.ref_left=None;self.ref_right=None;self.ref_ctrl_left=None;self.ref_ctrl_right=None
            self._filt_left_pose=None;self._filt_right_pose=None
            self.release_seen={'left':False,'right':False}
            # Stop publishing: controllers retain their previous targets and
            # gripper preload. Never synthesize a released trigger on loss.
            self.was_fresh=False;return
        for side in ARM_NAMES:
            grip=self._left_grip if side=='left' else self._right_grip
            if grip<self.grip_release_threshold:self.release_seen[side]=True
            if self.count_publishers(f'/{side}_forward_position_controller/commands')>1:
                raise RuntimeError('Multiple arm command sources; stop other teleop/replay nodes')
        self.was_fresh=True
        super()._timer_callback()
    def report(self):
        self.status_pub.publish(String(data=json.dumps({'input_fresh':self.fresh(),'seeded':self._seeded_from_joints,
            'left_active':self.active_left,'right_active':self.active_right,
            'left_homing':self._home_left is not None,'right_homing':self._home_right is not None,
            'model_urdf':str(self.model.path),'solver':'main Placo','startup_motion':False})))

def run():
    rclpy.init();node=PicoIK()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.stop_publishing();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':run()
