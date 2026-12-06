import unittest
from dase7503_chassis_bridge.protocol import encode_velocity, parse_state, wheels_mm_s

class SpeedLimitsTest(unittest.TestCase):
    def test_v5_accepts_manual_limits(self):
        for sign in (-1,1):
            self.assertEqual(encode_velocity(sign*.70, 0, 0, 5), ((sign*700, 0, 0),1.))
            self.assertEqual(encode_velocity(0, sign*.70, 0, 5), ((0, sign*700, 0),1.))
            self.assertEqual(encode_velocity(0, 0, sign*1.6, 5), ((0, 0, sign*1600),1.))

    def test_v5_rejects_above_manual_limits(self):
        for values in ((.701, 0, 0, 5), (0, 0, 1.701, 5), (.50, .50, 0, 5)):
            with self.assertRaises(ValueError):
                encode_velocity(*values)

    def test_combined_commands_scale_within_wheel_limit(self):
        for x,y,w in ((.49,.49,1.6),(.49,.49,-1.6),(-.49,-.49,-1.6)):
            wire,scale=encode_velocity(x,y,w,5)
            self.assertLess(scale,1.)
            self.assertLessEqual(max(map(abs,wheels_mm_s(wire))),1000.)

    def test_diagonal_translation_can_reach_body_ceiling(self):
        import math
        for angle in range(0,360,15):
            vx=.7*math.cos(math.radians(angle));vy=.7*math.sin(math.radians(angle))
            wire,scale=encode_velocity(vx,vy,0.,5)
            self.assertEqual(scale,1.)
            self.assertGreaterEqual(math.hypot(*wire[:2]),698.)
            self.assertLessEqual(max(map(abs,wheels_mm_s(wire))),1000.)

    def test_feedback_accepts_new_boundaries_but_rejects_excess(self):
        for command in ('700,0,0','0,-700,0','0,0,1600','0,0,-1600'):
            state=parse_state(f'STATE mv=7400 active=1 fault=0 cmd={command} t=0,0,0,0 speed=0,0,0,0 s1=0',5)
            self.assertEqual(state.command,tuple(map(int,command.split(','))))
        for command in ('701,0,0','0,0,1601','500,500,0'):
            with self.assertRaises(ValueError):
                parse_state(f'STATE mv=7400 active=1 fault=0 cmd={command} t=0,0,0,0 speed=0,0,0,0 s1=0',5)

    def test_v4_limits_unchanged(self):
        self.assertEqual(encode_velocity(.25, 0, 0, 4)[0], (250, 0, 0))
        for values in ((.251, 0, 0, 4), (0, 0, .701, 4)):
            with self.assertRaises(ValueError):
                encode_velocity(*values)

if __name__ == '__main__':
    unittest.main()
