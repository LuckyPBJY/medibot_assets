import copy,time,unittest
from medibot_lowlevel.xr_protocol import validate_frame

class XRProtocolTest(unittest.TestCase):
    def frame(self):
        packet={'version':1,'sent_monotonic_s':100.,'device_timestamp_ns':1,'buttons':[0]*8}
        for side in ['left','right']:packet[side]={'pose':[0,1,0,0,0,0,1],'axis':[0,0],'grip':0,'trigger':0}
        return packet
    def test_valid_stationary_frame_and_quaternion_normalization(self):
        packet=self.frame();packet['left']['pose'][-1]=1.01
        self.assertEqual(validate_frame(packet,100.1)['left']['pose'][-1],1.)
    def test_expired_and_uninitialized_frames_rejected(self):
        with self.assertRaises(ValueError):validate_frame(self.frame(),101.)
        packet=self.frame();packet['device_timestamp_ns']=0
        with self.assertRaises(ValueError):validate_frame(packet,100.1)
    def test_bad_inputs_rejected(self):
        for key,value in [('pose',[0,0,0,0,0,0,0]),('axis',[float('nan'),0]),('trigger',1.5)]:
            packet=self.frame();packet['left'][key]=value
            with self.assertRaises(ValueError):validate_frame(packet,100.1)

if __name__=='__main__':unittest.main()
