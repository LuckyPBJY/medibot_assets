"""Exercise real ROS/PhysX robot controls in the new floor, without Pico/CAN."""
from pathlib import Path
import json,sys,hashlib
import rclpy
from geometry_msgs.msg import Twist
MEDIBOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(MEDIBOT/'sim2real/scripts'))
from validate_control_stack import Validation
from medibot_lowlevel.model import ARM_NAMES,FINGER_NAMES

def main():
    rclpy.init();node=Validation()
    try:
        node.ready();before=node.q();start=node.position()
        for side,delta in [('left',.04),('right',-.04)]:node.targets[side][0]+=delta
        node.phase='floor_coordinated_robot_motion';node.pump(3,twist=[.04,0,0],grips={'left':.030,'right':.035})
        q=node.q();travel=node.position()-start
        arm_delta={s:q[ARM_NAMES[s][0]]-before[ARM_NAMES[s][0]] for s in ARM_NAMES}
        fingers={s:q[n] for s,n in FINGER_NAMES.items()};mimic=max(abs(q[n]-q[f'openarm_{s}_finger_joint2']) for s,n in FINGER_NAMES.items())
        node.phase='floor_stop';node.pump(1,twist=[0,0,0]);speed=max(abs(node.v()[n]) for n in node.model.wheel_names)
        scene_hash=hashlib.sha256((MEDIBOT/'ward/hospital_floor.usdc').read_bytes()).hexdigest()
        checks={'new_floor_loaded':node.status['scene']=='floor' and node.status['environment_usd_sha256']==scene_hash,
                'chassis_moves':float(travel[0])>.08,'left_arm_moves':arm_delta['left']>.02,'right_arm_moves':arm_delta['right']<-.02,
                'grippers_follow':abs(fingers['left']-.03)<.002 and abs(fingers['right']-.035)<.002,'fingers_coupled':mimic<.0002,
                'chassis_stops':speed<.08,'no_command_rejection':node.status['rejected_commands']==0}
        report={'passed':bool(all(checks.values())),'checks':checks,'scene_sha256':scene_hash,'chassis_travel_m':travel.tolist(),
                'arm_changes_rad':arm_delta,'finger_positions_m':fingers,'mimic_error_m':mimic,'stopped_wheel_speed_rad_s':speed,'runtime_status':node.status,
                'scope':'Actual current robot and ros2_control in the new floor; short coordinated movement, not autonomous navigation or pharmacy grasp.'}
        (MEDIBOT/'ward/floor_output/robot_runtime_validation.json').write_text(json.dumps(report,indent=2)+'\n')
        print('FLOOR_ROBOT_RUNTIME',json.dumps(report),flush=True);assert report['passed'],checks
    finally:
        node.base.publish(Twist());node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
