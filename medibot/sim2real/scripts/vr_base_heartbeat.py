"""main-compatible VR base input with periodic output and input-loss stop.

Use instead of main's rbm_base_control base_controller, not alongside it.
The main node only publishes on change, which is incompatible with a command
watchdog. This adapter retains its axis/deadzone/speed conventions for both
simulation and hardware ROS deployments; it never starts a CAN driver.
"""
import math,time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from medibot_lowlevel.model import load_config

class BaseHeartbeat(Node):
    def __init__(self):
        super().__init__('medibot_vr_base_heartbeat');cfg=load_config()['teleop']
        self.declare_parameter('linear_speed',cfg['base_linear_speed_m_s'])
        self.declare_parameter('angular_speed',cfg['base_angular_speed_rad_s'])
        self.declare_parameter('deadzone',cfg['base_deadzone']);self.declare_parameter('input_timeout_s',.3)
        self.declare_parameter('publish_hz',20.)
        self.demand=(0.,0.);self.received=-math.inf
        self.publisher=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Joy,'/vr/controller_input',self.on_joy,10)
        self.create_timer(1/float(self.get_parameter('publish_hz').value),self.publish_command,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
    def on_joy(self,msg):
        if len(msg.axes)<3 or not all(math.isfinite(v) for v in [msg.axes[1],msg.axes[2]]):
            self.demand=(0.,0.);return
        deadzone=float(self.get_parameter('deadzone').value)
        def axis(v):return 0. if abs(v)<deadzone else max(-1.,min(1.,float(v)))
        self.demand=(axis(msg.axes[1])*float(self.get_parameter('linear_speed').value),
            -axis(msg.axes[2])*float(self.get_parameter('angular_speed').value))
        self.received=time.monotonic()
    def publish_command(self):
        msg=Twist()
        if time.monotonic()-self.received<=float(self.get_parameter('input_timeout_s').value):
            msg.linear.x,msg.angular.z=self.demand
        self.publisher.publish(msg)

def main():
    rclpy.init();node=BaseHeartbeat()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.publisher.publish(Twist())
        node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
