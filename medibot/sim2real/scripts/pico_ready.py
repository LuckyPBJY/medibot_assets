"""Wait for the actual arm/gripper controllers, reject extra command sources."""
import time
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers

def main():
    rclpy.init();node=Node('medibot_pico_startup_check')
    client=node.create_client(ListControllers,'/controller_manager/list_controllers');deadline=time.monotonic()+60
    try:
        assert client.wait_for_service(timeout_sec=45),'No controller manager'
        # Fast DDS discovery of request and reply endpoints is asynchronous.
        # Let the newly-created client's reply reader match before any request.
        settle=time.monotonic()+2
        while time.monotonic()<settle:rclpy.spin_once(node,timeout_sec=.05)
        wanted=[s+'_'+c for s in ['left','right'] for c in ['forward_position_controller','gripper_controller']]
        while time.monotonic()<deadline:
            future=client.call_async(ListControllers.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=3)
            if future.done():
                states={c.name:c.state for c in future.result().controller}
                if all(states.get(n)=='active' for n in wanted):
                    assert all(node.count_publishers('/'+s+'_forward_position_controller/commands')==0 for s in ['left','right']),'An arm command producer is already running'
                    assert node.count_publishers('/cmd_vel')==0,'A base command producer is already running'
                    print('PICO_CONTROLLERS_READY',flush=True);return
        raise RuntimeError('Controllers not active')
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
