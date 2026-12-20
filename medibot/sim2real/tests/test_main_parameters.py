import json,re,unittest
import numpy as np
import yaml
from medibot_lowlevel.model import Model,SIM2REAL
from medibot_lowlevel.chassis import RangerKinematics,BaseController

class MainParametersTest(unittest.TestCase):
    def setUp(self):self.model=Model();self.cfg=self.model.config
    def test_gripper_motor_and_linear_pd_are_work_equivalent(self):
        g=self.cfg['gripper'];alpha=g['motor_radians_per_meter']
        for target,actual,velocity in [(0.,.02,.03),(.044,.01,-.02),(.022,.022,0.)]:
            motor_torque=g['motor_kp']*(-alpha*target+alpha*actual)+g['motor_kd']*(alpha*velocity)
            linear_force=g['kp']*(target-actual)-g['kd']*velocity
            self.assertAlmostEqual(linear_force,-alpha*motor_torque)
        self.assertEqual(g['motor_kp'],5.)
        self.assertEqual(g['motor_kd'],.1)
        self.assertEqual(g['force_limit_N'],333.)
    def test_control_geometry_matches_main_without_rewriting_cad(self):
        k=RangerKinematics(self.model)
        self.assertAlmostEqual(np.ptp(k.xy[:,1]),.364)
        self.assertAlmostEqual(np.ptp(k.xy[:,0]),.494)
        self.assertAlmostEqual(np.ptp(self.model.wheel_xy[:,1]),.370)
    def test_no_estimated_base_acceleration_ramp(self):
        c=BaseController(self.model);c.command([.1,0,0],0);c.step(np.zeros(4),.0025,.0025)
        np.testing.assert_allclose(c.velocity,[.1,0,0])
    def test_main_teleop_defaults(self):
        p=self.cfg['teleop']
        self.assertEqual(p['max_joint_vel_rad_s'],3.)
        self.assertEqual(p['hands_up_duration_s'],2.)
        self.assertEqual(p['control_rate'],50.)
        self.assertEqual(p['base_linear_speed_m_s'],.1)
        self.assertEqual(p['base_angular_speed_rad_s'],.2)
        self.assertEqual(p['base_deadzone'],.1)
        self.assertEqual(p['xr_publish_rate_hz'],60.)
    def test_parallel_steering_limit_matches_main(self):
        k=RangerKinematics(self.model);v,mode=k.interpret([0,.1,0])
        self.assertEqual(mode,'parallel');self.assertAlmostEqual(np.arctan2(v[1],v[0]),1.570)
    def test_arm_limits_match_main_bimanual_offsets(self):
        source=yaml.safe_load((SIM2REAL/'reference/main/arm_joint_limits.yaml').read_text())
        for side in ['left','right']:
            for i in range(1,8):
                s=source[f'joint{i}']['limit'];joint=self.model.joints[f'openarm_{side}_joint{i}']
                reflect=-1 if side=='left' and i==2 else 1
                offset=(-2.094396 if side=='left' else 0) if i==1 else ((-1 if side=='left' else 1)*np.pi/2 if i==2 else 0)
                bounds=sorted([s['lower']*reflect+offset,s['upper']*reflect+offset])
                self.assertAlmostEqual(joint.lower,bounds[0]);self.assertAlmostEqual(joint.upper,bounds[1])
                self.assertEqual(joint.effort,s['effort']);self.assertEqual(joint.velocity,s['velocity'])
    def test_main_link_inertials_are_not_scaled_with_geometry(self):
        arm=yaml.safe_load((SIM2REAL/'reference/main/arm_inertials.yaml').read_text())
        hand=yaml.safe_load((SIM2REAL/'reference/main/hand_inertials.yaml').read_text())
        for side in ['left','right']:
            for name,data in {**arm,**hand}.items():
                node=self.model.root.find(f"link[@name='openarm_{side}_{name}']/inertial")
                self.assertEqual(float(node.find('mass').get('value')),data['mass'])
                for key,value in data['inertia'].items():self.assertEqual(float(node.find('inertia').get('i'+key)),float(value))
                xyz=list(map(float,node.find('origin').get('xyz').split()))
                expected=[data['origin'][k]*(-1 if side=='left' and name in arm and k=='y' else 1) for k in ['x','y','z']]
                np.testing.assert_allclose(xyz,expected,rtol=0,atol=1e-15)
    def test_finger_limits_match_main_hand_description(self):
        for side in ['left','right']:
            for i in [1,2]:
                joint=self.model.joints[f'openarm_{side}_finger_joint{i}']
                self.assertEqual((joint.lower,joint.upper,joint.velocity,joint.effort),(0.,.044,10.,333.))
    def test_controller_parameters_are_main_values(self):
        actual=yaml.safe_load((SIM2REAL/'generated/controllers.yaml').read_text())
        expected=yaml.safe_load((SIM2REAL/'reference/main/controllers.yaml').read_text())
        actual.pop('joint_state_broadcaster')
        for config in actual.values():config['ros__parameters'].pop('use_sim_time',None)
        self.assertEqual(actual,expected)

if __name__=='__main__':unittest.main()
