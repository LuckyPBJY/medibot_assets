"""ROS-only functional test in a separate DDS domain; no simulator/hardware commands."""
from pathlib import Path
import json,signal,subprocess,sys,time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from medibot_lowlevel.model import MEDIBOT

def main():
    rclpy.init();node=Node('medibot_heartbeat_test');messages=[]
    node.create_subscription(Twist,'/cmd_vel',lambda m:messages.append((time.monotonic(),m.linear.x,m.angular.z)),10)
    joy=node.create_publisher(Joy,'/vr/controller_input',10)
    helper=subprocess.Popen([sys.executable,str(Path(__file__).with_name('vr_base_heartbeat.py'))])
    def pump(seconds,axes=None):
        end=time.monotonic()+seconds;last=0.
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)
            if axes is not None and time.monotonic()-last>.03:
                joy.publish(Joy(axes=list(map(float,axes))));last=time.monotonic()
    try:
        end=time.monotonic()+10
        while joy.get_subscription_count()<1 and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        assert joy.get_subscription_count()==1
        pump(.2);messages.clear();pump(1.2,[0,.5,0,0])
        steady=[m for m in messages if abs(m[1]-.05)<1e-6]
        pump(.5);stopped=messages[-1][1:]==(0.,0.)
        pump(.3,[0,4,-4,0]);bounded=abs(messages[-1][1]-.1)<1e-6 and abs(messages[-1][2]-.2)<1e-6
        pump(.3,[0,.05,.05,0]);deadzone=messages[-1][1:]==(0.,0.)
        result={'unchanged_input_nonzero_messages_in_1_2s':len(steady),'input_loss_stops':stopped,
            'speed_limits_enforced':bounded,'deadzone_matches_main':deadzone,
            'passed':bool(len(steady)>=15 and stopped and bounded and deadzone)}
        (MEDIBOT/'analysis/sim2real/vr_heartbeat_validation.json').write_text(json.dumps(result,indent=2))
        print('VR_HEARTBEAT_VALIDATED',json.dumps(result),flush=True);assert result['passed'],result
    finally:
        helper.send_signal(signal.SIGINT)
        try:helper.wait(timeout=3)
        except subprocess.TimeoutExpired:helper.kill();helper.wait()
        node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
