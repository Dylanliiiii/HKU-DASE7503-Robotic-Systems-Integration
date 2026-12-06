import math
import unittest
from dase7503_chassis_bridge.protocol import encode_velocity,parse_state,wheels_mm_s,identity_for
from dase7503_chassis_bridge.control import Controller

IDLE='STATE mv=7400 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 s1=0'

class V4Tests(unittest.TestCase):
    def test_explicit_identity_required(self):
        c=Controller(firmware_version=4);c.begin(0)
        c.receive(identity_for(2),.01)
        self.assertEqual(c.phase,'REJECTED');self.assertFalse(c.enabled)

    def test_v2_default_still_rejects_v4(self):
        c=Controller();c.begin(0);c.receive(identity_for(4),.01)
        self.assertEqual(c.phase,'REJECTED')

    def test_vector_limit_and_scaling(self):
        for x in range(-250,251,25):
            for y in range(-250,251,25):
                for w in (-700,0,700):
                    if math.hypot(x,y)>250:
                        with self.assertRaises(ValueError):encode_velocity(x/1000,y/1000,w/1000,4)
                    else:
                        wire,scale=encode_velocity(x/1000,y/1000,w/1000,4)
                        self.assertLessEqual(max(map(abs,wheels_mm_s(wire))),366+1e-9)
                        self.assertLessEqual(math.hypot(*wire[:2]),250+1e-9)

    def test_state_contract(self):
        self.assertEqual(parse_state(IDLE.replace('cmd=0,0,0','cmd=250,0,0'),4).command,(250,0,0))
        with self.assertRaises(ValueError):parse_state(IDLE.replace('cmd=0,0,0','cmd=250,250,0'),4)
        with self.assertRaises(ValueError):parse_state(IDLE.replace('cmd=0,0,0','cmd=250,0,0'))

    def test_high_rate_feedback_does_not_enable_motion(self):
        c=Controller(firmware_version=4,status_period=.02);c.begin(0)
        c.receive(identity_for(4),.01);c.receive(IDLE,.02);c.receive(IDLE,.04)
        c.take_output();c.tick(.07)
        self.assertIn('STATUS',c.take_output());self.assertFalse(c.enabled)
        self.assertTrue(c.set_enabled(True,.08)[0]);c.command(.10,0,0,.09);c.tick(.10)
        self.assertIn('V 100 0 0',c.take_output())
        c.set_enabled(False,.11);c.take_output();c.command(.10,0,0,.12);c.tick(.13)
        self.assertFalse(any(v.startswith('V ') for v in c.take_output()))
