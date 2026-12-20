"""Latch controller deactivation on feedback loss, including older Humble managers.

Restart the stack after a fault; recovery never silently reactivates controllers.
The physical backend separately holds applied targets on command loss.
"""
import json,time,os,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import ListControllers,SwitchController
from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from std_srvs.srv import Trigger

class FeedbackWatchdog(Node):
    def __init__(self):
        super().__init__('medibot_feedback_watchdog')
        cfg=json.loads((Path(__file__).resolve().parents[1]/'config/robot.json').read_text())['ros']
        self.timeout=cfg['state_timeout_s'];self.received=None;self.latched=False;self.pending=None;self.healthy_since=None
        self.create_subscription(JointState,cfg['state_topic'],self.receive,10)
        self.listing=self.create_client(ListControllers,'/controller_manager/list_controllers')
        self.switching=self.create_client(SwitchController,'/controller_manager/switch_controller')
        self.status=self.create_publisher(String,'/medibot/control/status',10)
        self.create_service(Trigger,'/medibot/control/reset_fault',self.reset_fault)
        self.create_timer(.05,self.check)
        self.create_timer(.1,self.report)
    def receive(self,msg):
        if len(msg.name)!=26 or len(set(msg.name))!=26 or len(msg.position)!=26 or len(msg.velocity)!=26:return
        if not all(math.isfinite(x) for x in [*msg.position,*msg.velocity]):return
        now=time.monotonic()
        if self.received is None or now-self.received>self.timeout:self.healthy_since=now
        self.received=now
    def reset_fault(self,request,response):
        now=time.monotonic()
        if self.pending is not None or self.received is None or now-self.received>self.timeout or self.healthy_since is None or now-self.healthy_since<.5:
            response.success=False;response.message='Fresh stable physical feedback required; wait and retry';return response
        self.latched=False;response.success=True;response.message='Fault cleared explicitly; controller activation is a separate operator action';return response
    def report(self):
        age=time.monotonic()-self.received if self.received is not None else None
        data={'fault_latched':self.latched,'feedback_fresh':age is not None and age<self.timeout,
            'feedback_age_s':age,'reported_monotonic_s':time.monotonic()}
        self.status.publish(String(data=json.dumps(data)))
        folder=Path(__file__).resolve().parents[2]/'analysis/sim2real/pico';folder.mkdir(parents=True,exist_ok=True)
        temporary=folder/'control_status.tmp';temporary.write_text(json.dumps(data));os.replace(temporary,folder/'control_status.json')
    def check(self):
        if self.latched or self.received is None or time.monotonic()-self.received<=self.timeout:return
        if self.pending is not None:return
        if not self.listing.service_is_ready() or not self.switching.service_is_ready():return
        self.pending=self.listing.call_async(ListControllers.Request())
        self.pending.add_done_callback(self.stop_controllers)
    def stop_controllers(self,future):
        names=[c.name for c in future.result().controller if c.state=='active' and c.name!='joint_state_broadcaster']
        if not names:self.latched=True;return
        request=SwitchController.Request(deactivate_controllers=names,strictness=1,
            activate_asap=True,timeout=Duration(sec=3))
        self.pending=self.switching.call_async(request);self.pending.add_done_callback(self.stopped)
    def stopped(self,future):
        self.latched=bool(future.result().ok);self.pending=None
        self.get_logger().error('Physical feedback lost: controllers stopped; explicit recovery required' if self.latched else 'Controller stop failed; retrying')

def main():
    rclpy.init();node=FeedbackWatchdog()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
