"""Single ROS launch for XR topic bridge, main IK adapter and base heartbeat."""
from pathlib import Path
import sys
from launch import LaunchDescription,LaunchService
from launch.actions import ExecuteProcess,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

def main():
    folder=Path(__file__).resolve().parent
    nodes=[ExecuteProcess(cmd=[sys.executable,str(folder/name),'--ros-args','-p','use_sim_time:=true'],output='screen')
        for name in ['pico_ros_bridge.py','pico_ik.py','vr_base_heartbeat.py']]
    handlers=[RegisterEventHandler(OnProcessExit(target_action=node,on_exit=[EmitEvent(event=Shutdown(reason='Pico ROS component exited'))])) for node in nodes]
    service=LaunchService();service.include_launch_description(LaunchDescription(nodes+handlers));return service.run()

if __name__=='__main__':raise SystemExit(main())
