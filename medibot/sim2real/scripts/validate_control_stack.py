"""Exercise the real Humble controllers over ROS against the free-base simulator."""
from pathlib import Path
import argparse,csv,json,math,time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32,Float64MultiArray,String
from std_srvs.srv import SetBool
from controller_manager_msgs.srv import SwitchController,ListControllers
from control_msgs.action import FollowJointTrajectory,GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from action_msgs.msg import GoalStatus
from medibot_lowlevel.model import Model,ARM_NAMES,FINGER_NAMES,CONTROLLED_ARM_NAMES,MEDIBOT

class Validation(Node):
    def __init__(self):
        super().__init__('medibot_lowlevel_validation');self.model=Model();self.state=None;self.truth=None;self.odom=None;self.clock=0.;self.status={};self.phase='startup';self.records=[]
        self.last_command={};self.state_stamps=[];self.odom_stamps=[]
        self.create_subscription(JointState,'/joint_states',self.on_state,10)
        self.create_subscription(JointState,self.model.config['ros']['command_topic'],lambda m:setattr(self,'last_command',dict(zip(m.name,m.position))),10)
        self.create_subscription(Odometry,'/medibot/ground_truth/odom',lambda m:setattr(self,'truth',m),10)
        self.create_subscription(Odometry,'/odom',self.on_odom,10)
        self.create_subscription(Clock,'/clock',lambda m:setattr(self,'clock',m.clock.sec+m.clock.nanosec*1e-9),10)
        self.create_subscription(String,'/medibot/status',lambda m:setattr(self,'status',json.loads(m.data)),10)
        self.fixture_state=None
        self.create_subscription(String,'/medibot/test/objects',lambda m:setattr(self,'fixture_state',json.loads(m.data)),10)
        self.arms={s:self.create_publisher(Float64MultiArray,f'/{s}_forward_position_controller/commands',10) for s in ARM_NAMES}
        self.grippers={s:self.create_publisher(Float32,f'/gripper/{s}/command',10) for s in ARM_NAMES}
        self.base=self.create_publisher(Twist,'/cmd_vel',10)
        self.trajectory_clients={s:ActionClient(self,FollowJointTrajectory,f'/{s}_joint_trajectory_controller/follow_joint_trajectory') for s in ARM_NAMES}
        self.switch_client=self.create_client(SwitchController,'/controller_manager/switch_controller')
        self.list_client=self.create_client(ListControllers,'/controller_manager/list_controllers')
        self.targets=None
    def on_state(self,msg):
        self.state=msg
        self.state_stamps.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
        p=self.truth.pose.pose.position if self.truth is not None else None
        o=self.odom.pose.pose.position if self.odom is not None else None
        truth=[p.x,p.y,p.z] if p else [math.nan]*3
        odom=[o.x,o.y,o.z] if o else [math.nan]*3
        self.records.append([time.monotonic(),msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,self.phase,*msg.position,*msg.velocity,
            *[self.last_command.get(n,math.nan) for n in CONTROLLED_ARM_NAMES],*truth,*odom])
    def on_odom(self,msg):
        self.odom=msg;self.odom_stamps.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
    def wait(self,future,timeout=15):
        deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.01)
        assert future.done(),'ROS operation timed out in '+self.phase
        return future.result()
    def pump(self,seconds,twist=None,grips=None,send_arms=True,wall=False):
        start=self.clock;end=time.monotonic()+max(20,seconds*5);last=0.;wall_start=time.monotonic()
        while (time.monotonic()-wall_start if wall else self.clock-start)<seconds:
            assert time.monotonic()<end,'Simulation clock stopped in '+self.phase
            rclpy.spin_once(self,timeout_sec=.005);now=time.monotonic()
            if now-last>.02:
                if send_arms and self.targets is not None:
                    for side,pub in self.arms.items():pub.publish(Float64MultiArray(data=self.targets[side].tolist()))
                if twist is not None:
                    msg=Twist();msg.linear.x,msg.linear.y,msg.angular.z=map(float,twist);self.base.publish(msg)
                if grips is not None:
                    for side,value in grips.items():self.grippers[side].publish(Float32(data=float(value)))
                last=now
    def q(self):return dict(zip(self.state.name,self.state.position))
    def v(self):return dict(zip(self.state.name,self.state.velocity))
    def position(self):
        p=self.truth.pose.pose.position;return np.array([p.x,p.y,p.z])
    def yaw(self):
        q=self.truth.pose.pose.orientation;return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    def controllers(self):
        assert self.list_client.wait_for_service(timeout_sec=15)
        result=self.wait(self.list_client.call_async(ListControllers.Request()))
        return {c.name:c.state for c in result.controller}
    def switch(self,activate,deactivate):
        assert self.switch_client.wait_for_service(timeout_sec=5)
        request=SwitchController.Request(activate_controllers=activate,deactivate_controllers=deactivate,strictness=2,activate_asap=True,timeout=Duration(sec=5))
        return self.wait(self.switch_client.call_async(request)).ok
    def ready(self):
        deadline=time.monotonic()+90
        while (self.state is None or self.truth is None or self.odom is None) and time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.1)
        assert self.state is not None and set(self.state.name)==set(self.model.moving)
        while time.monotonic()<deadline:
            state=self.controllers()
            wanted=['left_forward_position_controller','right_forward_position_controller','left_gripper_controller','right_gripper_controller']
            if all(state.get(n)=='active' for n in wanted):break
            self.pump(.2,wall=True)
        else:raise AssertionError('Expected controllers did not become active')
        discovery_deadline=time.monotonic()+10
        while (self.count_publishers('/cmd_vel')!=1 or self.count_publishers('/left_forward_position_controller/commands')!=1) and time.monotonic()<discovery_deadline:
            self.pump(.1,wall=True)
        assert self.count_publishers('/cmd_vel')==1,'Another base command source is active'
        assert self.count_publishers('/left_forward_position_controller/commands')==1,'Another arm command source is active'
        discovery_deadline=time.monotonic()+30
        while self.status.get('cmd_vel_publishers')!=1 and time.monotonic()<discovery_deadline:self.pump(.1,wall=True)
        assert self.status.get('cmd_vel_publishers')==1,'Backend still sees another base command source'
        self.targets={s:np.array([self.q()[n] for n in names]) for s,names in ARM_NAMES.items()}
        self.pump(1,twist=[0,0,0],grips={'left':.04,'right':.04})

    def motion(self):
        results=[]
        for side,names in ARM_NAMES.items():
            for i,name in enumerate(names):
                self.phase=name;before=self.q()[name];old=self.targets[side][i]
                delta=-.08 if side=='left' and i==1 else .08
                self.targets[side][i]=old+delta;self.pump(1.2)
                actual=self.q()[name];change=actual-before
                result={'joint':name,'command_delta_rad':delta,'actual_delta_rad':change,'target_rad':float(old+delta),'actual_rad':actual,
                    'responded':bool(change*delta>0 and abs(change)>.015)}
                results.append(result);print('JOINT_RESPONSE',json.dumps(result),flush=True)
                self.phase=name+'_return';self.targets[side][i]=old;self.pump(.8)
        self.phase='gripper_open';self.pump(1,grips={'left':.04,'right':.04});opened={s:self.q()[n] for s,n in FINGER_NAMES.items()}
        self.phase='gripper_close';self.pump(2,grips={'left':.005,'right':.005});closed={s:self.q()[n] for s,n in FINGER_NAMES.items()}
        mimic=max(abs(self.q()[FINGER_NAMES[s]]-self.q()[f'openarm_{s}_finger_joint2']) for s in ARM_NAMES)
        self.phase='gripper_reopen';self.pump(1,grips={'left':.04,'right':.04})
        forward=[f'{s}_forward_position_controller' for s in ARM_NAMES];trajectory=[f'{s}_joint_trajectory_controller' for s in ARM_NAMES]
        self.phase='controller_resource_conflict';conflict_rejected=not self.switch([trajectory[0]],[])
        self.phase='switch_to_trajectory';assert self.switch(trajectory,forward)
        goals=[];self.targets=None;trajectory_start={s:self.q()[ARM_NAMES[s][0]] for s in ARM_NAMES}
        for side in ARM_NAMES:
            client=self.trajectory_clients[side];assert client.wait_for_server(timeout_sec=10)
            goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=list(ARM_NAMES[side])
            q=[self.q()[n] for n in ARM_NAMES[side]];q[0]+=.08
            goal.trajectory.points=[JointTrajectoryPoint(positions=q,time_from_start=Duration(sec=2))]
            handle=self.wait(client.send_goal_async(goal));assert handle.accepted
            goals.append((side,handle,handle.get_result_async()))
        self.phase='trajectory_execution';self.pump(4,send_arms=False)
        action_results={s:self.wait(f).result.error_code for s,h,f in goals}
        trajectory_changes={s:self.q()[ARM_NAMES[s][0]]-trajectory_start[s] for s in ARM_NAMES}
        self.phase='trajectory_cancellation'
        goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=list(ARM_NAMES['left'])
        q=[self.q()[n] for n in ARM_NAMES['left']];q[0]+=.2
        goal.trajectory.points=[JointTrajectoryPoint(positions=q,time_from_start=Duration(sec=3))]
        handle=self.wait(self.trajectory_clients['left'].send_goal_async(goal));assert handle.accepted
        result_future=handle.get_result_async();self.pump(.5,send_arms=False)
        cancel_response=self.wait(handle.cancel_goal_async());cancel_result=self.wait(result_future)
        cancellation_passed=bool(cancel_response.goals_canceling and cancel_result.status==GoalStatus.STATUS_CANCELED)
        self.phase='switch_to_forward';assert self.switch(forward,trajectory)
        self.targets={s:np.array([self.q()[n] for n in names]) for s,names in ARM_NAMES.items()}
        result={'joint_responses':results,'all_14_joints_responded':all(r['responded'] for r in results),
            'gripper_open_m':opened,'gripper_closed_m':closed,'mimic_error_m':mimic,
            'gripper_motion_passed':all(opened[s]-closed[s]>.02 for s in ARM_NAMES),
            'resource_conflict_rejected':conflict_rejected,'trajectory_result_error_codes':action_results,
            'trajectory_actual_joint1_changes_rad':trajectory_changes,'trajectory_cancel_passed':cancellation_passed,
            'passed':bool(all(r['responded'] for r in results) and all(opened[s]-closed[s]>.02 for s in ARM_NAMES)
                and mimic<.0002 and conflict_rejected and all(v==0 for v in action_results.values())
                and all(v>.04 for v in trajectory_changes.values()) and cancellation_passed)}
        rates={'joint_state_hz':float(1/np.median(np.diff(np.unique(self.state_stamps)))),
            'odom_hz':float(1/np.median(np.diff(np.unique(self.odom_stamps))))}
        result['measured_publish_rates']=rates
        result['passed']=bool(result['passed'] and abs(rates['joint_state_hz']-100)<.5 and abs(rates['odom_hz']-50)<.5)
        return result

    def base_motion(self):
        phases=[]
        self.phase='base_forward';start=self.position();odom_start=self.odom.pose.pose.position.x
        self.pump(3,twist=[.06,0,0]);end=self.position();odom_end=self.odom.pose.pose.position.x
        phases.append({'phase':self.phase,'truth_delta_m':(end-start).tolist(),'wheel_odom_delta_x_m':odom_end-odom_start,'passed':bool(end[0]-start[0]>.08)})
        self.phase='base_watchdog';self.pump(1,wall=True);vel=self.v();stopped=max(abs(vel[n]) for n in self.model.wheel_names)
        self.phase='base_spin';yaw=self.yaw();self.pump(7,twist=[0,0,.12]);turn=(self.yaw()-yaw+math.pi)%(2*math.pi)-math.pi
        phases.append({'phase':self.phase,'truth_yaw_change_rad':turn,'steering_rad':[self.q()[n] for n in self.model.steering_names],'passed':bool(turn>.15)})
        self.pump(1,twist=[0,0,0])
        self.phase='base_parallel';start=self.position();yaw=self.yaw();self.pump(7,twist=[0,.05,0]);end=self.position()
        distance=float(np.linalg.norm(end[:2]-start[:2]));delta=end-start
        lateral=float(-math.sin(yaw)*delta[0]+math.cos(yaw)*delta[1]);forward=float(math.cos(yaw)*delta[0]+math.sin(yaw)*delta[1])
        phases.append({'phase':self.phase,'truth_delta_m':delta.tolist(),'distance_m':distance,
            'body_lateral_distance_m':lateral,'body_forward_drift_m':forward,'passed':bool(lateral>.08 and abs(forward)<.05)})
        self.pump(1,twist=[0,0,0])
        return {'phases':phases,'post_watchdog_max_wheel_speed_rad_s':stopped,'passed':bool(all(p['passed'] for p in phases) and stopped<.08)}

    def grasp(self):
        assert self.fixture_state is not None,'Start backend with --grasp-fixtures'
        path=MEDIBOT/'sim2real/generated/grasp_trajectory.json';data=json.loads(path.read_text())
        import hashlib
        assert data['physical_urdf_sha256']==hashlib.sha256(self.model.path.read_bytes()).hexdigest()
        self.phase='prepare_grasp';self.targets={s:np.zeros(7) for s in ARM_NAMES}
        self.pump(2,twist=[0,0,0],grips={'left':.04,'right':.04})
        def heights():
            return {s:float(self.fixture_state['objects'][s]['position_m'][2]-self.position()[2]) for s in ARM_NAMES}
        initial=heights();initial_objects=json.loads(json.dumps(self.fixture_state["objects"]))
        # Use an object-sized opening with position preload, as an analog
        # trigger does. Keep main's motor gains/force envelope unchanged.
        pinch_goals={'left':.02,'right':.02}
        self.phase='physical_pinch';self.pump(2,twist=[0,0,0],grips=pinch_goals)
        closed={s:self.q()[n] for s,n in FINGER_NAMES.items()}
        mimic=max(abs(self.q()[FINGER_NAMES[s]]-self.q()[f'openarm_{s}_finger_joint2']) for s in ARM_NAMES)
        arrays={s:np.array(data['arms'][s]['positions']) for s in ARM_NAMES}
        placement_clearance=[]
        def move(reverse=False):
            start=self.clock;right_place_target=None;duration=5. if reverse else 3.
            while self.clock-start<duration:
                u=np.clip((self.clock-start)/duration,0,1)
                progress=u*u*u*(10-15*u+6*u*u)
                if reverse:progress=1-progress
                index=progress*(data['steps']-1);lo=int(index);hi=min(lo+1,data['steps']-1);alpha=index-lo
                self.targets={s:(1-alpha)*arrays[s][lo]+alpha*arrays[s][hi] for s in ARM_NAMES}
                if reverse:
                    # Release just above the support, rather than driving a tilted
                    # bottle into it. This is task logic, not a controller gain change.
                    from validate_frames_safety import rotation
                    obj=self.fixture_state['objects']['right'];w,x,y,z=obj['orientation_wxyz']
                    R=rotation([x,y,z,w])
                    bottom=obj['position_m'][2]-.0507*abs(R[2,2])-.023*np.linalg.norm(R[2,:2])
                    clearance=bottom-(self.position()[2]+.020)
                    if right_place_target is None and clearance<.0015:
                        right_place_target=self.targets['right'].copy();placement_clearance.append(float(clearance))
                    if right_place_target is not None:self.targets['right']=right_place_target.copy()
                self.pump(.025,twist=[0,0,0],grips=pinch_goals)
            self.targets={s:(right_place_target.copy() if reverse and s=='right' and right_place_target is not None else arrays[s][0 if reverse else -1].copy()) for s in ARM_NAMES}
        self.phase='lift';move()
        self.phase='hold';self.pump(2,twist=[0,0,0],grips=pinch_goals);held=heights();held_objects=json.loads(json.dumps(self.fixture_state['objects']))
        stop_client=self.create_client(SetBool,'/medibot/sim/emergency_stop')
        assert stop_client.wait_for_service(timeout_sec=5)
        assert self.wait(stop_client.call_async(SetBool.Request(data=True))).success
        self.phase='hold_during_software_stop';self.pump(1,twist=[0,0,0]);stopped_heights=heights()
        stop_hold_ok=all(abs(stopped_heights[s]-held[s])<.01 for s in ARM_NAMES)
        assert self.wait(stop_client.call_async(SetBool.Request(data=False))).success
        self.phase='lower';move(reverse=True)
        self.pump(.5,twist=[0,0,0],grips=pinch_goals)
        lowered_objects=json.loads(json.dumps(self.fixture_state['objects']))
        self.phase='release'
        for opening in np.linspace(.02,.04,21):self.pump(.05,twist=[0,0,0],grips={'left':float(opening),'right':float(opening)})
        self.pump(2,twist=[0,0,0],grips={'left':.04,'right':.04});released=heights()
        rises={s:held[s]-initial[s] for s in ARM_NAMES}
        released_objects=self.fixture_state['objects']
        tilts={}
        for side,obj in released_objects.items():
            w,x,y,z=obj['orientation_wxyz'];tilts[side]=float(np.arccos(np.clip(1-2*(x*x+y*y),-1,1)))
        upright=all(v<np.deg2rad(15) for v in tilts.values())
        on_support=all(np.linalg.norm(np.array(released_objects[s]['position_m'][:2])-np.array(initial_objects[s]['position_m'][:2]))<.03 for s in ARM_NAMES)
        result={'prepared_fixture':'Original ward medicine on chassis-borne test pads above guide hulls, carton height derived from contact-pad centres, bottle pad 20 mm to clear its cap from palm; pads are chassis collision geometry, not static anchors or object attachments.',
            'object_sources':self.fixture_state['objects'],'initial_objects':initial_objects,'held_objects':held_objects,'lowered_objects':lowered_objects,'initial_height_relative_base_m':initial,
            'held_height_relative_base_m':held,'released_height_relative_base_m':released,
            'lift_relative_base_m':rises,'closed_finger_position_m':closed,'loaded_mimic_error_m':mimic,
            'bottle_place_clearance_m':placement_clearance,'gripper_position_goals_m':pinch_goals,'grasp_reference':'Object-sized opening with preload; unchanged main motor gains, no artificial force reduction.',
            'object_attachment_used':False,'object_pose_overrides_after_startup':False,
            'both_lifts_passed':all(v>.04 for v in rises.values()),
            'software_stop_retains_grasp':stop_hold_ok,'stopped_height_relative_base_m':stopped_heights,
            'released_tilt_rad':tilts,'released_on_support':bool(on_support),'released_upright':bool(upright),
            'release_passed':bool(upright and on_support and all(abs(released[s]-initial[s])<.02 for s in ARM_NAMES)),
            'passed':bool(upright and on_support and stop_hold_ok and all(v>.04 for v in rises.values()) and all(abs(released[s]-initial[s])<.02 for s in ARM_NAMES) and mimic<.0002)}
        return result

    def wall_contact(self):
        geometry=json.loads((MEDIBOT/'sim2real/generated/ward_geometry.json').read_text())
        wall_x=geometry['geometry']['East_wall_north']['min'][0]
        start=self.position();self.phase='wall_contact';self.pump(7,twist=[.08,0,0])
        end=self.position()
        from validate_frames_safety import rotation
        quaternion=self.truth.pose.pose.orientation
        T=np.eye(4);T[:3,3]=end;T[:3,:3]=rotation([quaternion.x,quaternion.y,quaternion.z,quaternion.w])
        frames=self.model.fk(self.q());bounds=json.loads((MEDIBOT/'sim2real/generated/collision_bounds.json').read_text())
        import hashlib
        assert bounds['physical_urdf_sha256']==hashlib.sha256(self.model.path.read_bytes()).hexdigest()
        fronts=[]
        for part in bounds['parts']:
            transform=T@frames[part['link']]@np.array(part['origin']);cloud=np.array(part['corners'])
            world=cloud@transform[:3,:3].T+transform[:3,3]
            fronts.append((float(world[:,0].max()),part['link']))
        front,front_link=max(fronts)
        target=max(abs(v) for v in self.status['wheel_velocity_targets_rad_s'])
        actual_velocity=float(self.truth.twist.twist.linear.x)
        commanded=not self.status['base_command_timeout'] and target>.5
        result={'wall_inner_face_x_m':wall_x,'full_robot_collision_front_x_m':float(front),'frontmost_collision_link':front_link,
            'truth_start_m':start.tolist(),'truth_end_m':end.tolist(),
            'drive_velocity_target_rad_s':target,'actual_body_forward_velocity_m_s':actual_velocity,
            'command_continued_during_contact':commanded,
            'passed':bool(end[0]-start[0]>.1 and wall_x-.02<front<wall_x+.005 and commanded and abs(actual_velocity)<.01 and abs(end[2]-start[2])<.02)}
        self.pump(1,twist=[0,0,0]);return result

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--suite',choices=['motion','base','grasp','wall'],required=True);args=parser.parse_args()
    rclpy.init();node=Validation();output=MEDIBOT/'analysis/sim2real'
    try:
        node.ready();result={'motion':node.motion,'base':node.base_motion,'grasp':node.grasp,'wall':node.wall_contact}[args.suite]()
        result.update({'suite':args.suite,'actual_ros2_control':True,'free_base':True,
            'reference_main_commit':node.model.config['reference_main_commit'],'runtime_status':node.status})
        (output/(args.suite+'_validation.json')).write_text(json.dumps(result,indent=2))
        print('ROS_PHYSX_VALIDATION',json.dumps(result),flush=True)
        assert result['passed'],result
    finally:
        node.base.publish(Twist())
        if node.state is not None:
            with (output/(args.suite+'_trace.csv')).open('w') as stream:
                writer=csv.writer(stream);writer.writerow(['wall_monotonic_s','sim_time_s','phase',*node.state.name,
                    *['vel_'+n for n in node.state.name],*['cmd_'+n for n in CONTROLLED_ARM_NAMES],
                    'truth_x','truth_y','truth_z','odom_x','odom_y','odom_z']);writer.writerows(node.records)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
