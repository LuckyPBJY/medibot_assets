import math
import unittest
import numpy as np
from medibot_lowlevel.model import Model, CONTROLLED_ARM_NAMES
from medibot_lowlevel.chassis import RangerKinematics, WheelOdometry, BaseController

class ChassisTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.model=Model()

    def test_independent_reference_motions(self):
        k=RangerKinematics(self.model)
        # Analytic cases verify URDF -Z steering/+Y drive signs independently.
        s,w=k.inverse([.1,0,0],np.zeros(4))
        np.testing.assert_allclose(s,0);np.testing.assert_allclose(w,.1/k.radius)
        s,w=k.inverse([0,.1,0],np.zeros(4))
        np.testing.assert_allclose(s,-math.pi/2);np.testing.assert_allclose(w,.1/k.radius)
        s,w=k.inverse([0,0,.2],np.zeros(4))
        for (x,y),angle,speed in zip(k.xy,-s,w*k.radius):
            np.testing.assert_allclose([speed*math.cos(angle),speed*math.sin(angle)],[-.2*y,.2*x],atol=1e-12)

    def test_kinematic_reconstruction_and_limits(self):
        k=RangerKinematics(self.model);rng=np.random.default_rng(2026)
        for _ in range(200):
            desired=rng.uniform([-.1,-.1,-.2],[.1,.1,.2]);current=rng.uniform(-2.1,2.1,4)
            s,w=k.inverse(desired,current);v,residual=k.forward(s,w)
            np.testing.assert_allclose(v,desired,atol=1e-12)
            self.assertLess(residual,1e-12)
            self.assertTrue(np.all(np.abs(s)<=2.1))

    def test_feedback_odometry_analytic_circle(self):
        k=RangerKinematics(self.model);odom=WheelOdometry(k)
        s,w=k.inverse([.1,0,.2],np.zeros(4))
        for _ in range(1000):odom.update(s,w,.01)
        np.testing.assert_allclose(odom.pose,[.5*math.sin(2),.5*(1-math.cos(2)),2],atol=1e-10)

    def test_odometry_uses_actual_stopped_wheels(self):
        k=RangerKinematics(self.model);odom=WheelOdometry(k)
        for _ in range(100):odom.update(np.zeros(4),np.zeros(4),.01)
        np.testing.assert_array_equal(odom.pose,0)

    def test_main_driver_modes(self):
        k=RangerKinematics(self.model)
        v,mode=k.interpret([.01,0,.2]);self.assertEqual(mode,'spin');self.assertEqual(v[0],0)
        v,mode=k.interpret([0,.1,.2]);self.assertEqual(mode,'parallel');self.assertEqual(v[2],0)
        v,mode=k.interpret([.1,0,.1]);self.assertEqual(mode,'dual_ackermann')
        v,mode=k.interpret([2,2,6]);self.assertLessEqual(np.linalg.norm(v[:2]),1.50000001)
        v,mode=k.interpret([0,0,6]);self.assertEqual(v[2],4.8)

    def test_watchdog_and_no_uncommanded_steering(self):
        c=BaseController(self.model);s=np.array([.2,-.4,.1,.2]);target,w=c.step(s,.01,0)
        np.testing.assert_array_equal(target,s);np.testing.assert_array_equal(w,0)
        c.command([.1,0,0],0);c.step(np.zeros(4),.01,.01)
        _,w=c.step(np.zeros(4),.01,1);self.assertTrue(c.timed_out);np.testing.assert_array_equal(w,0)

    def test_malformed_commands_rejected(self):
        k=RangerKinematics(self.model)
        for value in ([math.nan,0,0],[0,math.inf,0],[1,2]):
            with self.assertRaises(ValueError):k.interpret(value)
        with self.assertRaises(ValueError):self.model.validate_position_command(['fr_wheel_joint'],[1])
        with self.assertRaises(ValueError):self.model.validate_position_command([CONTROLLED_ARM_NAMES[0]],[math.nan])
        with self.assertRaises(ValueError):self.model.validate_position_command(['openarm_left_finger_joint1'],[.05])

if __name__=='__main__':unittest.main()
