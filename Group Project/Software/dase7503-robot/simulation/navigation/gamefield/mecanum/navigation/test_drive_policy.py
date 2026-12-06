import math
import unittest
from drive_policy import constrain, travel_limit, wheel_speeds, CAPS, WHEEL_LIMIT

class PolicyTests(unittest.TestCase):
    def test_all_wheels_and_mode_limits_including_diagonal_and_rotation(self):
        for mode, cap in CAPS.items():
            for x in [-.8,-.3,0,.3,.8]:
                for y in [-.8,-.3,0,.3,.8]:
                    for w in [-1,0,1]:
                        vx,vy,wz=constrain(x,y,w,mode)
                        self.assertLessEqual(math.hypot(vx,vy),cap+1e-9)
                        self.assertLessEqual(max(map(abs,wheel_speeds(vx,vy,wz))),WHEEL_LIMIT+1e-9)
                        # Scaling preserves reverse/sideways direction instead of forcing forward travel.
                        self.assertAlmostEqual(vx*y,vy*x)
                        self.assertGreaterEqual(wz*w,0)

    def test_invalid_commands_stop(self):
        for bad in [float('nan'),float('inf'),-float('inf')]:
            self.assertEqual(constrain(bad,0,0,'empty'),(0,0,0))
        self.assertEqual(constrain(1,1,1,'unknown'),(0,0,0))

    def test_goal_braking_and_loaded_cruise(self):
        self.assertAlmostEqual(travel_limit('empty',3),CAPS['empty'])
        self.assertAlmostEqual(travel_limit('loaded',3),CAPS['loaded'])
        self.assertAlmostEqual(travel_limit('empty',.07),.08)
        speeds=[travel_limit('empty',d) for d in [.07,.08,.1,.15,.2,.5]]
        self.assertEqual(speeds,sorted(speeds))
        self.assertLessEqual(travel_limit('empty',None),.10)

if __name__=='__main__':unittest.main()
