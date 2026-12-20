import re
import unittest
import numpy as np
from medibot_lowlevel.model import Model,CONTROLLED_ARM_NAMES,SIM2REAL
from medibot_lowlevel.servo import ArmTargets

class ArmProtocolTest(unittest.TestCase):
    def setUp(self):
        self.model=Model();self.arm=ArmTargets(self.model)
        self.arm.seed({n:.03 if 'finger' in n else 0. for n in CONTROLLED_ARM_NAMES})
    def test_gains_match_pinned_hardware_source(self):
        header=(SIM2REAL/'reference/main/hardware.hpp').read_text()
        for kind in ['kp','kd']:
            text=re.search(r'DEFAULT_'+kind.upper()+r'\s*=\s*\{([^}]+)',header).group(1)
            values=[float(x) for x in text.split(',')][:7]
            self.assertEqual(values,self.model.config['arms'][kind])
    def test_invalid_packet_is_atomic(self):
        before=self.arm.target.copy();positions=[self.arm.target[n] for n in CONTROLLED_ARM_NAMES]
        positions[0]=.1;positions[-1]=float('nan')
        with self.assertRaises(ValueError):self.arm.command(CONTROLLED_ARM_NAMES,positions,1)
        self.assertEqual(self.arm.target,before)
        with self.assertRaises(ValueError):self.arm.command(CONTROLLED_ARM_NAMES[:7],positions[:7],1)
    def test_startup_holds_measured_state_and_hardware_targets_are_direct(self):
        initial=self.arm.position.copy();self.arm.step(.0025);self.assertEqual(self.arm.position,initial)
        positions=[self.arm.target[n] for n in CONTROLLED_ARM_NAMES];positions[0]=1.
        self.arm.command(CONTROLLED_ARM_NAMES,positions,0)
        self.arm.step(.0025)
        self.assertEqual(self.arm.position[CONTROLLED_ARM_NAMES[0]],1.)
    def test_numerical_roundoff_at_gripper_limit_is_not_a_bad_packet(self):
        values=[self.arm.target[n] for n in CONTROLLED_ARM_NAMES]
        values[7]=.04400155
        self.arm.command(CONTROLLED_ARM_NAMES,values,0)
        self.assertEqual(self.arm.target[CONTROLLED_ARM_NAMES[7]],.044)
    def test_freeze_discards_pending_motion_and_preserves_applied_preload(self):
        values=[self.arm.target[n] for n in CONTROLLED_ARM_NAMES];values[0]=1.;values[7]=0.
        self.arm.command(CONTROLLED_ARM_NAMES,values,0)
        for _ in range(40):self.arm.step(.0025)
        applied=self.arm.position.copy();self.assertEqual(applied[CONTROLLED_ARM_NAMES[0]],1.)
        self.assertEqual(applied[CONTROLLED_ARM_NAMES[7]],0.)
        self.arm.freeze()
        for _ in range(400):self.assertEqual(self.arm.step(.0025),applied)
    def test_fault_freeze_holds_measured_arm_but_keeps_blocked_gripper_preload(self):
        names=CONTROLLED_ARM_NAMES;values=[self.arm.target[n] for n in names];values[0]=1.;values[7]=0.
        self.arm.command(names,values,0)
        for _ in range(40):self.arm.step(.0025)
        measured=self.arm.position.copy();measured[names[0]]=.1;measured[names[7]]=.02
        self.arm.freeze(measured)
        self.assertEqual(self.arm.target[names[0]],.1)
        self.assertEqual(self.arm.target[names[7]],0.)

if __name__=='__main__':unittest.main()
