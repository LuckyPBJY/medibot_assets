"""External ROS 2 Humble controller manager and main's separate gripper process.

Run in the isolated Humble environment after building medibot_isaac_hardware.
Never invokes CAN, the real hardware plugin, camera drivers or the policy stack.
"""
from pathlib import Path
import argparse,sys
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--mode',choices=['forward','trajectory'],default='forward')
    args=parser.parse_args();here=Path(__file__).resolve().parents[1]
    robot=(here/'generated/robot.urdf').read_text();controllers=str(here/'generated/controllers.yaml')
    # Do not globally remap __node: controller plugins construct their own nodes
    # in this process and must retain their individual YAML parameter names.
    manager=Node(package='controller_manager',executable='ros2_control_node',
        parameters=[{'robot_description':robot,'use_sim_time':True},controllers],output='screen')
    publisher=Node(package='robot_state_publisher',executable='robot_state_publisher',name='robot_state_publisher',
        parameters=[{'robot_description':robot,'use_sim_time':True,'publish_frequency':100.}],output='screen')
    suffix='forward_position_controller' if args.mode=='forward' else 'joint_trajectory_controller'
    selected=[f'{side}_{suffix}' for side in ['left','right']]
    active=Node(package='controller_manager',executable='spawner',arguments=[
        'joint_state_broadcaster','left_gripper_controller','right_gripper_controller',*selected,
        '--param-file',controllers,'--controller-manager-timeout','60','--switch-timeout','20'],output='screen')
    inactive=[f'{side}_{"joint_trajectory_controller" if args.mode=="forward" else "forward_position_controller"}' for side in ['left','right']]
    spawner_inactive=Node(package='controller_manager',executable='spawner',arguments=[*inactive,
        '--inactive','--param-file',controllers,'--controller-manager-timeout','60'],output='screen')
    gripper=ExecuteProcess(cmd=[sys.executable,str(here/'reference/main/gripper_cmd_node.py'),
        '--ros-args','-p','use_sim_time:=true'],output='screen')
    watchdog=ExecuteProcess(cmd=[sys.executable,str(here/'scripts/feedback_watchdog.py')],output='screen')
    def after_active(event,context):
        if event.returncode!=0:return [EmitEvent(event=Shutdown(reason='Controller activation failed'))]
        return [spawner_inactive,gripper,watchdog]
    def stop_on_failure(event,context):
        return [EmitEvent(event=Shutdown(reason='Required ROS process exited'))]
    def inactive_finished(event,context):
        return [EmitEvent(event=Shutdown(reason='Inactive controllers failed to configure'))] if event.returncode else []
    description=LaunchDescription([manager,publisher,active,
        RegisterEventHandler(OnProcessExit(target_action=active,on_exit=after_active)),
        RegisterEventHandler(OnProcessExit(target_action=spawner_inactive,on_exit=inactive_finished)),
        RegisterEventHandler(OnProcessExit(target_action=manager,on_exit=stop_on_failure)),
        RegisterEventHandler(OnProcessExit(target_action=watchdog,on_exit=stop_on_failure)),
        RegisterEventHandler(OnProcessExit(target_action=publisher,on_exit=stop_on_failure))])
    service=LaunchService();service.include_launch_description(description)
    return service.run()

if __name__=='__main__':raise SystemExit(main())
