"""Explicit operator recovery: measured IK seed → clear fault → activate controls."""
from pathlib import Path
import json,time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from controller_manager_msgs.srv import ListControllers,SwitchController
from builtin_interfaces.msg import Duration

def main():
    rclpy.init();node=Node('medibot_pico_recovery');result={'success':False}
    clients={name:node.create_client(kind,topic) for name,kind,topic in [
        ('seed',Trigger,'/medibot/teleop/reseed'),('reset',Trigger,'/medibot/control/reset_fault'),
        ('list',ListControllers,'/controller_manager/list_controllers'),('switch',SwitchController,'/controller_manager/switch_controller')]}
    def call(name,request):
        future=clients[name].call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=8)
        if not future.done():raise RuntimeError(name+' service timed out')
        return future.result()
    try:
        for client in clients.values():
            if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Recovery service unavailable; restart the stack once to load the updated nodes')
        settle=time.monotonic()+2
        while time.monotonic()<settle:rclpy.spin_once(node,timeout_sec=.05)
        for name in ['seed','reset']:
            response=call(name,Trigger.Request())
            if not response.success:raise RuntimeError(response.message)
        states={c.name:c.state for c in call('list',ListControllers.Request()).controller}
        wanted=[s+'_'+c for s in ['left','right'] for c in ['forward_position_controller','gripper_controller']]
        missing=[n for n in wanted if states.get(n)!='active']
        if missing:
            response=call('switch',SwitchController.Request(activate_controllers=missing,strictness=2,
                activate_asap=True,timeout=Duration(sec=5)))
            if not response.ok:raise RuntimeError('Controller activation refused')
        states={c.name:c.state for c in call('list',ListControllers.Request()).controller}
        if not all(states.get(n)=='active' for n in wanted):raise RuntimeError('Controllers are not all active')
        result={'success':True,'message':'控制已恢复；先松开握把，再按 X/A 或重新握持','controllers':states}
    except Exception as error:result={'success':False,'message':str(error)}
    finally:
        folder=Path(__file__).resolve().parents[2]/'analysis/sim2real/pico'
        (folder/'recovery_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps(result,ensure_ascii=False),flush=True);node.destroy_node();rclpy.try_shutdown()
    return 0 if result['success'] else 1

if __name__=='__main__':raise SystemExit(main())
