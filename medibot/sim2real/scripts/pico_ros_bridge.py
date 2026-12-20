"""Validated loopback XR packets → the main branch's ROS VR input topics."""
import json,socket,time,os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from std_msgs.msg import Float32,String
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Joy
from medibot_lowlevel.xr_protocol import PORT,validate_frame
from medibot_lowlevel.model import load_config

class PicoBridge(Node):
    def __init__(self):
        super().__init__('medibot_pico_bridge');self.declare_parameter('port',PORT)
        self.declare_parameter('publish_rate',load_config()['teleop']['xr_publish_rate_hz'])
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',int(self.get_parameter('port').value)));self.sock.setblocking(False)
        self.last_received=-float('inf');self.last_device=0;self.rejected=0
        self.pose={s:self.create_publisher(PoseStamped,f'/vr/{s}_controller/pose',10) for s in ['left','right']}
        self.grip={s:self.create_publisher(Float32,f'/vr/{s}_grip',10) for s in self.pose}
        self.trigger={s:self.create_publisher(Float32,f'/vr/{s}_gripper',10) for s in self.pose}
        self.joy=self.create_publisher(Joy,'/vr/controller_input',10)
        self.status=self.create_publisher(String,'/medibot/teleop/xr_status',10)
        wall=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1/float(self.get_parameter('publish_rate').value),self.read,clock=wall);self.create_timer(.1,self.report,clock=wall)
    def read(self):
        latest=None
        for _ in range(128):
            try:raw,_=self.sock.recvfrom(8192)
            except BlockingIOError:break
            try:
                candidate=validate_frame(json.loads(raw))
                if candidate['device_timestamp_ns']==self.last_device:raise ValueError('Repeated source timestamp')
                self.last_device=candidate['device_timestamp_ns'];latest=candidate
            except (ValueError,KeyError,TypeError,OverflowError):self.rejected+=1
        if latest is None:return
        self.last_received=time.monotonic()
        for s in self.pose:
            p=latest[s];msg=PoseStamped();msg.header.frame_id='headset_world';msg.header.stamp=self.get_clock().now().to_msg()
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=p['pose'][:3]
            msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=p['pose'][3:]
            self.pose[s].publish(msg);self.grip[s].publish(Float32(data=p['grip']));self.trigger[s].publish(Float32(data=p['trigger']))
        joy=Joy();joy.header.stamp=self.get_clock().now().to_msg();joy.axes=latest['left']['axis']+latest['right']['axis'];joy.buttons=latest['buttons'];self.joy.publish(joy)
    def report(self):
        age=time.monotonic()-self.last_received
        data={'connected':age<=.3,'age_s':age if age<float('inf') else None,
            'device_timestamp_ns':self.last_device,'rejected_packets':self.rejected,'reported_monotonic_s':time.monotonic()}
        self.status.publish(String(data=json.dumps(data)))
        folder=Path(__file__).resolve().parents[2]/'analysis/sim2real/pico';folder.mkdir(parents=True,exist_ok=True)
        temporary=folder/'live_xr_status.tmp';temporary.write_text(json.dumps(data));os.replace(temporary,folder/'live_xr_status.json')

def main():
    rclpy.init();node=PicoBridge()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.sock.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
