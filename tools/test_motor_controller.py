import copy, json, struct, tempfile, time, unittest
from pathlib import Path
from unittest.mock import patch
import motor_controller as m
BASE=Path(__file__).with_name('motor_config.json')
class FakeNode:
    def __init__(self):self.state=3;self.faults=0;self.commands=[];self.fail=False
    def stop(self):self.commands.append('stop'); self.state=6 if self.faults else 3
    def wait_state(self,states,*args,**kw):
        if self.state not in states:raise m.MotorError('state mismatch')
        return self.status()
    def config(self):
        c=m.load_config(BASE)  # mirror the config file so the fake never drifts from it
        return dict(calibrated=True,encoder_valid=True,library_ok=True,bus_v=c['bus_voltage'],cap_v=c['voltage_cap'],kp=c['left']['kp'],ki=c['left']['ki'])
    def get_param(self,k):return m.load_config(BASE)['node_parameters'][k]
    def arm(self):self.state=4
    def rpm(self,r):
        if self.fail:raise OSError('I2C error')
        self.commands.append(r);self.state=5 if r else 4
    def status(self):return m.Telemetry(self.state,self.faults,0,0,0,0,0)
class Tests(unittest.TestCase):
    def setUp(self):self.c=m.load_config(BASE)
    def driver(self):
        d=m.DualDrive(None,self.c,object());d.nodes=[FakeNode(),FakeNode()];d.start();return d
    def test_config(self):
        self.assertEqual(self.c['right']['direction'],-1)
        self.assertEqual(len(m.PARAMS),14)
    def test_reject_voltage(self):
        c=copy.deepcopy(self.c);c['voltage_cap']=3.1
        with tempfile.TemporaryDirectory() as tmp:
            f=Path(tmp)/'test.json';f.write_text(json.dumps(c))
            with self.assertRaises(ValueError):m.load_config(f)
    def test_telemetry(self):
        t=m.Telemetry.decode(struct.pack('<BBBBHhhhi',0xa5,4,5,0,12345,-600,600,-1000,-4096))
        self.assertEqual((t.angle,t.rpm,t.target,t.vq,t.counts),(123.45,-60,60,-1,-4096))
        with self.assertRaises(m.MotorError):m.Telemetry.decode(bytes(16))
    def test_ramp(self):
        self.assertEqual(m.ramp(0,100,.1,80,50),8)
        self.assertEqual(m.ramp(2,-100,.1,80,50),0)
        self.assertEqual(m.ramp(-20,-5,.1,80,50),-15)
    def test_drive_signs_and_zero(self):
        d=self.driver();d.set_target(60,60);d.last_step-=.04;d.step()
        self.assertGreater(d.nodes[0].commands[-1],0);self.assertLess(d.nodes[1].commands[-1],0)
        d.set_target(0,0);d.last_step-=.08;d.step()
        self.assertEqual(d.nodes[0].state,4);self.assertEqual(d.nodes[1].state,4)
        self.assertTrue(d.active)
    def test_stale_command_stops_both(self):
        d=self.driver();d.last_command-=1
        with self.assertRaises(m.MotorError):d.step()
        self.assertFalse(d.active);self.assertTrue(all(n.commands[-1]=='stop' for n in d.nodes))
    def test_i2c_error_stops_both(self):
        d=self.driver();d.nodes[1].fail=True;d.set_target(60,60)
        with self.assertRaises(OSError):d.step()
        self.assertFalse(d.active);self.assertTrue(all(n.commands[-1]=='stop' for n in d.nodes))
    def test_node_fault_stops_both(self):
        d=self.driver();d.nodes[1].faults=8;d.nodes[1].state=6
        with self.assertRaises(m.MotorError):d.step()
        self.assertTrue(all(n.commands[-1]=='stop' for n in d.nodes))
    def test_protocol_constants(self):
        self.assertEqual((m.CLEAR_FAULT,m.READ_PARAM,m.SET_PARAM),(0x15,0x16,0x17))
if __name__=='__main__':unittest.main()
