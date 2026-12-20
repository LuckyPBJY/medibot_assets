"""Verify both moving arms, independent grippers and free chassis together."""
import csv,json,math
import numpy as np
import rclpy
from validate_control_stack import Validation
from medibot_lowlevel.model import ARM_NAMES,FINGER_NAMES,CONTROLLED_ARM_NAMES,MEDIBOT
from geometry_msgs.msg import Twist

def main():
    rclpy.init();node=Validation();out=MEDIBOT/'analysis/sim2real'
    try:
        node.ready();node.phase='coordinated_arms_grippers_and_base'
        before=node.q();start=node.position();yaw=node.yaw()
        for side,delta in [('left',.08),('right',-.08)]:node.targets[side][0]+=delta
        node.pump(3.,twist=[.03,0,0],grips={'left':.02,'right':.03})
        q=node.q();travel=node.position()-start
        forward=float(math.cos(yaw)*travel[0]+math.sin(yaw)*travel[1])
        arm_changes={s:q[ARM_NAMES[s][0]]-before[ARM_NAMES[s][0]] for s in ARM_NAMES}
        fingers={s:q[n] for s,n in FINGER_NAMES.items()}
        mimic=max(abs(q[n]-q[f'openarm_{s}_finger_joint2']) for s,n in FINGER_NAMES.items())
        checks={'base_moves_while_arms_move':forward>.05,
            'left_arm_follows':arm_changes['left']>.04,'right_arm_follows':arm_changes['right']<-.04,
            'grippers_independently_follow':abs(fingers['left']-.02)<.002 and abs(fingers['right']-.03)<.002,
            'fingers_remain_coupled':mimic<.0002,'no_rejected_commands':node.status['rejected_commands']==0,
            'one_base_command_source':node.status['cmd_vel_publishers']==1,
            'one_hardware_command_source':node.status['hardware_command_publishers']==1}
        node.phase='coordinated_stop';node.pump(1.,twist=[0,0,0])
        speed=max(abs(node.v()[n]) for n in node.model.wheel_names);checks['base_stops']=speed<.08
        report={'passed':bool(all(checks.values())),'checks':checks,'forward_travel_m':forward,
            'arm_joint1_changes_rad':arm_changes,'finger_positions_m':fingers,'loaded_mimic_error_m':mimic,
            'stopped_wheel_speed_rad_s':speed,'runtime_status':node.status}
        (out/'coordination_validation.json').write_text(json.dumps(report,indent=2));print('COORDINATION_VALIDATION',json.dumps(report),flush=True)
        assert report['passed'],report
    finally:
        node.base.publish(Twist())
        if node.state is not None:
            with (out/'coordination_trace.csv').open('w') as stream:
                writer=csv.writer(stream);writer.writerow(['wall_monotonic_s','sim_time_s','phase',*node.state.name,
                    *['vel_'+n for n in node.state.name],*['cmd_'+n for n in CONTROLLED_ARM_NAMES],
                    'truth_x','truth_y','truth_z','odom_x','odom_y','odom_z']);writer.writerows(node.records)
        node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
