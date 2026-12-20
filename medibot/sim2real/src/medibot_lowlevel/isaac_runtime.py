"""Free-base PhysX execution backend; ROS commands and measured states only.

Import after SimulationApp startup and enabling the ROS 2 bridge. Physical robot
poses are only initialized at startup, never overridden during motion or grasping.
"""
from pathlib import Path
import hashlib,json,math,time,xml.etree.ElementTree as ET
import numpy as np
from .model import Model,ARM_NAMES,FINGER_NAMES,CONTROLLED_ARM_NAMES,MEDIBOT
from .chassis import BaseController,WheelOdometry
from .servo import ArmTargets

class Runtime:
    def __init__(self,app,args):
        from isaacsim.core.api import World
        from isaacsim.core.prims import Articulation
        from pxr import UsdPhysics,PhysxSchema,UsdLux,UsdGeom,Gf
        import omni.kit.commands,omni.usd
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile,DurabilityPolicy
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import Twist,TransformStamped
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import String
        from std_srvs.srv import SetBool
        from tf2_msgs.msg import TFMessage
        self.app=app;self.args=args;self.model=Model();self.cfg=self.model.config;self.dt=self.cfg['physics']['dt']
        self.types=dict(JointState=JointState,Twist=Twist,Transform=TransformStamped,Odometry=Odometry,Clock=Clock,String=String,TF=TFMessage)
        self.world=World(physics_dt=self.dt,rendering_dt=1/60,backend='numpy')
        self.environment_sha256=''
        if args.scene=='empty':self.world.scene.add_default_ground_plane(static_friction=.9,dynamic_friction=.8,restitution=0)
        if args.scene in ['ward','floor']:
            stage=omni.usd.get_context().get_stage()
            scene_root='/HospitalFloor' if args.scene=='floor' else '/Ward'
            scene_file='hospital_floor.usdc' if args.scene=='floor' else 'standard_patient_ward.usdc'
            self.environment_sha256=hashlib.sha256((MEDIBOT/'ward'/scene_file).read_bytes()).hexdigest()
            ward=stage.DefinePrim(scene_root);ward.GetReferences().AddReference(str(MEDIBOT/'ward'/scene_file),'/World')
            # Keep the ward's collision floor/walls, with one active physics scene.
            inherited_scene=stage.GetPrimAtPath(scene_root+'/PhysicsScene')
            if inherited_scene:inherited_scene.SetActive(False)
        ok,config=omni.kit.commands.execute('URDFCreateImportConfig');assert ok
        config.merge_fixed_joints=True;config.fix_base=False;config.create_physics_scene=False
        config.import_inertia_tensor=True;config.distance_scale=1;config.convex_decomp=False
        config.parse_mimic=True;config.self_collision=True
        had_templates=bool(omni.usd.get_context().get_stage().GetPrimAtPath('/colliders'))
        ok,path=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(self.model.path),import_config=config,dest_path='');assert ok
        stage=omni.usd.get_context().get_stage();self.stage=stage;self.robot_path=path
        import sys
        sys.path.insert(0,str(MEDIBOT/'scripts'))
        from robot_interaction_physics import configure
        # Importer instances collision groups. Expose their shapes before authoring
        # physics overrides; ordinary traversal otherwise silently skips all shapes.
        for prim in list(stage.Traverse()):
            if str(prim.GetPath()).startswith(path+'/') and prim.GetName()=='collisions' and prim.IsInstance():
                prim.SetInstanceable(False)
        # The URDF importer's hidden source meshes also collide at world zero.
        # Author the original enable flags on robot instances before disabling
        # templates, because the imported links inherit their USD attributes.
        templates=stage.GetPrimAtPath('/colliders')
        if templates and not had_templates:
            from pxr import Usd
            for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    attr=UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr()
                    attr.Set(attr.Get())
            for prim in Usd.PrimRange(templates):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
        configure(stage,path,self.model.path)
        self.grasp_contact_shapes=[]
        for prim in stage.Traverse():
            if not str(prim.GetPath()).startswith(path+'/'):continue
            name=prim.GetName()
            if '_contact_pad/' in str(prim.GetPath()) and prim.HasAPI(UsdPhysics.CollisionAPI):
                # A 16 mm wide rubber pad has a finite patch resisting bottle roll.
                # These contact approximations need real-pad calibration.
                contact=PhysxSchema.PhysxCollisionAPI.Apply(prim)
                contact.CreateTorsionalPatchRadiusAttr(.008)
                contact.CreateMinTorsionalPatchRadiusAttr(.003)
                self.grasp_contact_shapes.append(str(prim.GetPath()))
            for schema in prim.GetAppliedSchemas():
                if schema.startswith('PhysxMimicJointAPI:'):
                    prefix='physxMimicJoint:'+schema.split(':',1)[1]+':'
                    prim.GetAttribute(prefix+'naturalFrequency').Set(self.cfg['gripper']['mimic_frequency_hz'])
                    prim.GetAttribute(prefix+'dampingRatio').Set(self.cfg['gripper']['mimic_damping_ratio'])
            if prim.HasAPI(UsdPhysics.DriveAPI,'angular'):
                drive=UsdPhysics.DriveAPI(prim,'angular')
                for side,names in ARM_NAMES.items():
                    if name in names:
                        i=names.index(name);drive.CreateTypeAttr('force')
                        drive.CreateStiffnessAttr(self.cfg['arms']['kp'][i]);drive.CreateDampingAttr(self.cfg['arms']['kd'][i])
                        drive.CreateMaxForceAttr(self.model.joints[name].effort)
                if name in self.model.steering_names:
                    drive.CreateTypeAttr('force');drive.CreateStiffnessAttr(self.cfg['base']['steering_kp'])
                    drive.CreateDampingAttr(self.cfg['base']['steering_kd']);drive.CreateMaxForceAttr(self.cfg['base']['steering_force_limit_Nm'])
                if name in self.model.wheel_names:
                    drive.CreateTypeAttr('force');drive.CreateStiffnessAttr(0);drive.CreateDampingAttr(self.cfg['base']['wheel_kd'])
                    drive.CreateMaxForceAttr(self.cfg['base']['wheel_force_limit_Nm'])
            if prim.HasAPI(UsdPhysics.DriveAPI,'linear') and 'finger_joint' in name:
                drive=UsdPhysics.DriveAPI(prim,'linear');follower=name.endswith('2')
                drive.CreateStiffnessAttr(0 if follower else self.cfg['gripper']['kp'])
                drive.CreateDampingAttr(0 if follower else self.cfg['gripper']['kd'])
                drive.CreateMaxForceAttr(0 if follower else self.cfg['gripper']['force_limit_N'])
        self.collision_shape_count=sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in stage.Traverse() if str(p.GetPath()).startswith(path+'/'))
        assert self.collision_shape_count==386,self.collision_shape_count
        assert len(self.grasp_contact_shapes)==4,self.grasp_contact_shapes
        print('GRASP_TORSIONAL_CONTACT_SHAPES',json.dumps(self.grasp_contact_shapes),flush=True)
        self.robot=self.world.scene.add(Articulation(prim_paths_expr=path,name='medibot',
            positions=np.array([[args.x,args.y,self.cfg['physics']['spawn_z']]])))
        dome=UsdLux.DomeLight.Define(stage,'/MedibotReviewLight');dome.CreateIntensityAttr(1000)
        self.fixture_objects=[]
        self.world.reset();self.names=list(self.robot.dof_names);self.index=self.model.bind(self.names)
        q=np.zeros((1,len(self.names)),np.float32)
        for side,names in ARM_NAMES.items():
            for n,v in zip(names,self.cfg['arms']['initial_joint_position_rad']):q[0,self.index[n]]=v
            q[0,self.index[FINGER_NAMES[side]]]=self.cfg['gripper']['open_m']
            q[0,self.index[f'openarm_{side}_finger_joint2']]=self.cfg['gripper']['open_m']
        self.robot.set_joint_positions(q);self.robot.set_joint_velocities(np.zeros_like(q))
        self.robot.set_joint_position_targets(q);self.robot.set_joint_velocity_targets(np.zeros_like(q))
        if args.grasp_fixtures:
            # World.reset performs an initial physics update with default closed
            # fingers. Spawn test objects only after the open state is initialized,
            # otherwise that first update imparts a false penetration impulse.
            from .fixtures import add_fixtures
            self.fixture_objects=add_fixtures(self.world,stage,self.model,args,path)
            self.world.step(render=False)
            for _,body,_,_ in self.fixture_objects:body.initialize()
        self.arm=ArmTargets(self.model);self.arm.seed(dict(zip(self.names,q[0])))
        self.base=BaseController(self.model);self.odom=WheelOdometry(self.base.kinematics)
        self.steer_i=[self.index[n] for n in self.model.steering_names];self.wheel_i=[self.index[n] for n in self.model.wheel_names]
        self.sim_time=0.;self.step_count=0;self.paused=False;self.emergency=False;self.rejections=0;self.last_error=''
        self.arm_stale_latched=True;self.feedback_enabled=True
        self.last_q=self.robot.get_joint_positions()[0].copy();self.last_v=self.robot.get_joint_velocities()[0].copy();self.last_effort=[]
        self.arm.seed(dict(zip(self.names,self.last_q)))
        self.last_pose=np.zeros(3);self.last_twist=np.zeros(3)
        self.last_base_wheel_targets=np.zeros(4);self.last_base_steering_targets=np.zeros(4)
        self.last_position=np.array([args.x,args.y,self.cfg['physics']['spawn_z']]);self.last_orientation=np.array([1.,0,0,0])
        self.last_linear=np.zeros(3);self.last_angular=np.zeros(3)
        rclpy.init();self.node=Node('medibot_isaac_runtime')
        self.clock_pub=self.node.create_publisher(Clock,'/clock',10)
        self.state_pub=self.node.create_publisher(JointState,self.cfg['ros']['state_topic'],10)
        self.public_state_pub=self.node.create_publisher(JointState,'/joint_states',10)
        self.odom_pub=self.node.create_publisher(Odometry,'/odom',10)
        self.truth_pub=self.node.create_publisher(Odometry,'/medibot/ground_truth/odom',10)
        self.tf_pub=self.node.create_publisher(TFMessage,'/tf',10)
        static_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_pub=self.node.create_publisher(TFMessage,'/tf_static',static_qos)
        self.status_pub=self.node.create_publisher(String,'/medibot/status',10)
        self.test_state_pub=self.node.create_publisher(JointState,'/medibot/test/joint_states',10) if args.test_faults else None
        self.fixture_pub=self.node.create_publisher(String,'/medibot/test/objects',10) if self.fixture_objects else None
        self.node.create_subscription(JointState,self.cfg['ros']['command_topic'],self.on_arm,10)
        self.node.create_subscription(Twist,'/cmd_vel',self.on_base,10)
        self.node.create_service(SetBool,'/medibot/sim/pause',self.on_pause)
        self.node.create_service(SetBool,'/medibot/sim/emergency_stop',self.on_emergency)
        if args.test_faults:self.node.create_service(SetBool,'/medibot/test/feedback_enabled',self.on_feedback_enabled)
        ground=self.cfg['physics']['spawn_z']-.003
        # ROS world/odom have their zero-height plane at the initial chassis frame,
        # matching the planar real driver. sim_world retains the physical floor.
        self.static_pub.publish(TFMessage(transforms=[self.transform('sim_world','world',[args.x,args.y,ground],[1,0,0,0]),
            self.transform('world','odom',[0,0,0],[1,0,0,0])]))
        self.video=None;self.annotator=None;self.render_product=None;self.frames=0;self.next_frame=0.
        if args.video or args.gui or args.preview_image:
            import omni.replicator.core as rep
            import imageio.v2 as imageio
            camera=UsdGeom.Camera.Define(stage,'/MedibotReviewCamera');camera.CreateFocalLengthAttr(35)
            camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(27)
            camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
            position=Gf.Vec3d(args.x+.95,args.y-.85,.85) if args.grasp_fixtures else Gf.Vec3d(args.x+1.8,args.y-2.1,1.55)
            if args.scene=='floor':position=Gf.Vec3d(args.x+2.2,args.y-.65,1.7)
            if args.scene=='ward' and args.x>1.2:position=Gf.Vec3d(args.x-1.8,args.y-1.8,1.55)
            target=Gf.Vec3d(args.x+.21,args.y,.43) if args.grasp_fixtures else Gf.Vec3d(args.x,args.y,.75)
            UsdGeom.Xformable(camera).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
                position,target,Gf.Vec3d(0,0,1)).GetInverse())
            self.render_product=rep.create.render_product(str(camera.GetPath()),(960,720))
            self.annotator=rep.AnnotatorRegistry.get_annotator('rgb');self.annotator.attach([self.render_product])
            if args.gui:
                from isaacsim.core.utils.viewports import set_camera_view
                set_camera_view(eye=np.array(position),target=np.array(target))
            if args.video:
                Path(args.video).parent.mkdir(parents=True,exist_ok=True)
                self.video=imageio.get_writer(args.video,fps=12,codec='libx264',quality=8,macro_block_size=1)
            if args.preview_image:Path(args.preview_image).parent.mkdir(parents=True,exist_ok=True)
            # Compile/warm the image and viewport graphs before controllers may
            # activate. A cold frame can exceed the feedback watchdog budget.
            for _ in range(8):rep.orchestrator.step(rt_subframes=1,delta_time=0.,pause_timeline=False)
            self.annotator.get_data()
        print('MEDIBOT_PHYSX_READY',json.dumps({'robot_path':path,'dof_names':self.names,'domain':self.cfg['ros']['domain_id']}),flush=True)
        self.publish()

    def stamp(self):
        from builtin_interfaces.msg import Time
        ns=round(self.sim_time*1e9);return Time(sec=ns//1000000000,nanosec=ns%1000000000)
    def transform(self,parent,child,xyz,quaternion):
        t=self.types['Transform']();t.header.stamp=self.stamp();t.header.frame_id=parent;t.child_frame_id=child
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,xyz)
        t.transform.rotation.w,t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z=map(float,quaternion)
        return t
    def reject(self,reason):
        self.rejections+=1;self.last_error=str(reason)
        self.node.get_logger().warning('Rejected command: '+str(reason))
    def on_arm(self,message):
        if self.paused or self.emergency:return
        try:
            if self.node.count_publishers(self.cfg['ros']['command_topic'])>1:raise ValueError('Multiple physical arm command publishers')
            self.arm.command(message.name,message.position,time.monotonic())
            self.arm_stale_latched=False
        except ValueError as error:self.reject(error)
    def on_base(self,message):
        if self.paused or self.emergency:return
        try:
            if self.node.count_publishers('/cmd_vel')>1:raise ValueError('Multiple cmd_vel publishers')
            if any(abs(v)>1e-9 for v in [message.linear.z,message.angular.x,message.angular.y]):
                raise ValueError('Ranger only supports planar velocity')
            self.base.command([message.linear.x,message.linear.y,message.angular.z],time.monotonic())
        except ValueError as error:self.reject(error)
    def on_pause(self,request,response):
        self.paused=bool(request.data);self.base.reset()
        if self.paused:self.world.pause()
        else:self.world.play()
        response.success=True;response.message='Paused' if self.paused else 'Resumed; fresh base command required'
        return response
    def on_emergency(self,request,response):
        self.emergency=bool(request.data);self.base.reset()
        self.arm.freeze(dict(zip(self.names,self.last_q)));self.arm_stale_latched=True
        response.success=True;response.message='Emergency stop latched' if self.emergency else 'Released; targets remain rate-limited'
        return response
    def on_feedback_enabled(self,request,response):
        self.feedback_enabled=bool(request.data)
        response.success=True;response.message='Physical feedback enabled' if self.feedback_enabled else 'Normal feedback disabled for watchdog verification'
        return response
    def tick(self):
        if time.monotonic()-self.arm.last_received>self.cfg['ros']['command_timeout_s'] and not self.arm_stale_latched:
            # Stop pursuing a target ahead of the arm, retain gripper preload.
            self.arm.freeze(dict(zip(self.names,self.last_q)));self.arm_stale_latched=True
        targets=self.arm.step(self.dt)
        steering,speed=self.base.step(self.last_q[self.steer_i],self.dt,time.monotonic())
        if self.emergency:speed[:]=0.
        self.last_base_wheel_targets=speed.copy();self.last_base_steering_targets=steering.copy()
        q=self.last_q.copy();v=np.zeros_like(q)
        for n,value in targets.items():q[self.index[n]]=value
        for i,value in zip(self.steer_i,steering):q[i]=value
        for i,value in zip(self.wheel_i,speed):v[i]=value
        self.robot.set_joint_position_targets(q[None,:]);self.robot.set_joint_velocity_targets(v[None,:])
        self.world.step(render=False);self.step_count+=1;self.sim_time=self.step_count*self.dt
        self.last_q=self.robot.get_joint_positions()[0].copy();self.last_v=self.robot.get_joint_velocities()[0].copy()
        if not np.isfinite(np.r_[self.last_q,self.last_v]).all():raise RuntimeError('Non-finite physical joint state')
        self.last_pose,self.last_twist=self.odom.update(self.last_q[self.steer_i],self.last_v[self.wheel_i],self.dt)
        p,o=self.robot.get_world_poses();self.last_position=p[0].copy();self.last_orientation=o[0].copy()
        self.last_linear=self.robot.get_linear_velocities()[0].copy();self.last_angular=self.robot.get_angular_velocities()[0].copy()
        # Do not substitute target/estimated torques for measured effort. An empty
        # array explicitly means effort is unavailable in this backend version.
        if self.step_count%4==0:self.publish()
        # A render product explicitly drives Kit even while the desktop is
        # locked/occluded. Bare world.render() can throttle for ~0.7 s per frame.
        if self.annotator is not None and self.sim_time>=self.next_frame:
            import omni.replicator.core as rep
            rep.orchestrator.step(rt_subframes=1 if self.args.gui else 2,delta_time=0.,pause_timeline=False)
            data=self.annotator.get_data()
            if self.video is not None and data is not None and len(data):self.video.append_data(data[:,:,:3]);self.frames+=1
            if self.args.preview_image and data is not None and len(data):
                from PIL import Image
                import os
                destination=Path(self.args.preview_image);temporary=destination.with_suffix('.tmp.jpg')
                Image.fromarray(data[:,:,:3]).save(temporary,format='JPEG',quality=85)
                os.replace(temporary,destination)
            self.next_frame+=1/12
    def publish(self):
        self.clock_pub.publish(self.types['Clock'](clock=self.stamp()))
        message=self.types['JointState']();message.header.stamp=self.stamp()
        message.name=self.names;message.position=list(map(float,self.last_q));message.velocity=list(map(float,self.last_v));message.effort=self.last_effort
        if self.feedback_enabled:self.state_pub.publish(message);self.public_state_pub.publish(message)
        if self.test_state_pub is not None:self.test_state_pub.publish(message)
        x,y,yaw=self.last_pose;orientation=[math.cos(yaw/2),0,0,math.sin(yaw/2)]
        odom=self.types['Odometry']();odom.header.stamp=self.stamp();odom.header.frame_id='odom';odom.child_frame_id='base_link'
        odom.pose.pose.position.x=float(x);odom.pose.pose.position.y=float(y)
        odom.pose.pose.orientation.w=orientation[0];odom.pose.pose.orientation.z=orientation[3]
        odom.twist.twist.linear.x=float(self.last_twist[0]);odom.twist.twist.linear.y=float(self.last_twist[1]);odom.twist.twist.angular.z=float(self.last_twist[2])
        # Nonzero nominal uncertainty; residual is a consistency indicator, not a calibrated covariance.
        for i,var in zip([0,7,14,21,28,35],[.0025,.0025,1e3,1e3,1e3,.01]):
            odom.pose.covariance[i]=var;odom.twist.covariance[i]=var
        odom_due=self.step_count%round(1/(self.dt*self.cfg['physics']['odom_hz']))==0
        if odom_due:self.odom_pub.publish(odom)
        truth=self.types['Odometry']();truth.header.stamp=self.stamp();truth.header.frame_id='sim_world';truth.child_frame_id='ground_truth_base_link'
        truth.pose.pose.position.x,truth.pose.pose.position.y,truth.pose.pose.position.z=map(float,self.last_position)
        truth.pose.pose.orientation.w,truth.pose.pose.orientation.x,truth.pose.pose.orientation.y,truth.pose.pose.orientation.z=map(float,self.last_orientation)
        # Twist must be expressed in child frame, unlike the simulator's world velocity.
        from scipy.spatial.transform import Rotation
        rot=Rotation.from_quat(self.last_orientation[[1,2,3,0]]).as_matrix()
        linear=rot.T@self.last_linear;angular=rot.T@self.last_angular
        truth.twist.twist.linear.x,truth.twist.twist.linear.y,truth.twist.twist.linear.z=map(float,linear)
        truth.twist.twist.angular.x,truth.twist.twist.angular.y,truth.twist.twist.angular.z=map(float,angular)
        if odom_due:self.truth_pub.publish(truth)
        if self.fixture_pub is not None:
            objects={name:{'position_m':obj.get_world_pose()[0].tolist(),'orientation_wxyz':obj.get_world_pose()[1].tolist(),'mass_kg':mass,'source':source}
                for name,obj,mass,source in self.fixture_objects}
            self.fixture_pub.publish(self.types['String'](data=json.dumps({'sim_time':self.sim_time,'objects':objects})))
        self.tf_pub.publish(self.types['TF'](transforms=[self.transform('odom','base_link',[x,y,0],orientation),
            self.transform('sim_world','ground_truth_base_link',self.last_position,self.last_orientation)]))
        if self.step_count%40==0 or self.paused:
            status={'sim_time':self.sim_time,'scene':self.args.scene,'environment_usd_sha256':self.environment_sha256,'paused':self.paused,'emergency_stop':self.emergency,
                'base_command_timeout':self.base.timed_out,
                'arm_hardware_command_timeout':time.monotonic()-self.arm.last_received>self.cfg['ros']['command_timeout_s'],
                'feedback_enabled':self.feedback_enabled,
                'base_mode':self.base.mode,'wheel_odom_residual_m_s':self.odom.residual,
                'cmd_vel_publishers':self.node.count_publishers('/cmd_vel'),
                'hardware_command_publishers':self.node.count_publishers(self.cfg['ros']['command_topic']),
                'wheel_velocity_targets_rad_s':self.last_base_wheel_targets.tolist(),
                'steering_position_targets_rad':self.last_base_steering_targets.tolist(),
                'rejected_commands':self.rejections,'last_command_error':self.last_error,
                'collision_shape_count':self.collision_shape_count,'torsional_contact_pad_count':len(self.grasp_contact_shapes),
                'effort_feedback_available':False,'physics_dt':self.dt,'arm_drive_type':'force',
                'reference_main_commit':self.cfg['reference_main_commit']}
            self.status_pub.publish(self.types['String'](data=json.dumps(status)))
    def run(self):
        import rclpy
        start=time.monotonic();deadline=start
        try:
            while self.app.is_running() and rclpy.ok():
                rclpy.spin_once(self.node,timeout_sec=0.)
                if self.args.duration and time.monotonic()-start>self.args.duration:break
                if self.paused:
                    self.world.render();self.publish();time.sleep(.01);deadline=time.monotonic();continue
                self.tick()
                if not self.args.no_pacing:
                    deadline+=self.dt;remaining=deadline-time.monotonic()
                    if remaining>0:time.sleep(remaining)
                    elif remaining<-.1:deadline=time.monotonic()
        finally:
            if self.video is not None:self.video.close()
            if self.annotator is not None:self.annotator.detach();self.render_product.destroy()
            self.world.stop();self.node.destroy_node();rclpy.shutdown()
            print('MEDIBOT_RUNTIME_STOPPED',json.dumps({'steps':self.step_count,'sim_time':self.sim_time,'video_frames':self.frames}),flush=True)
