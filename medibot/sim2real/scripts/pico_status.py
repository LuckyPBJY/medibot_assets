"""Print current Pico, IK and physical-backend status without sending commands."""
import json,time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

def main():
    rclpy.init();node=Node('medibot_pico_status');state={}
    for name,topic in [('xr','/medibot/teleop/xr_status'),('ik','/medibot/teleop/ik_status'),('physics','/medibot/status')]:
        node.create_subscription(String,topic,lambda m,n=name:state.update({n:json.loads(m.data)}),10)
    deadline=time.monotonic()+3
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    print(json.dumps(state,indent=2,ensure_ascii=False))
    node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
