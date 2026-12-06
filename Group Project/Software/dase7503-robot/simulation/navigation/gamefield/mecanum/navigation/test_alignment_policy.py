import math,unittest
from alignment_policy import braking_speed,alignment_command
class BrakingTests(unittest.TestCase):
    def test_target_profile_fits_available_deceleration(self):
        # v dv/ds is the acceleration needed to follow the target speed curve.
        # Verify both transitions, including the square-root / proportional join.
        for cap,gain,deceleration,available in [(.3,5.,.35,.8),(.65,4.,.4,1.)]:
            for i in range(1,1500):
                distance=i/1000;h=1e-6
                v=braking_speed(distance,cap,gain,deceleration)
                slope=(braking_speed(distance+h,cap,gain,deceleration)-braking_speed(distance-h,cap,gain,deceleration))/(2*h)
                self.assertLessEqual(v*abs(slope),available+1e-5)
    def test_vector_limit_direction_and_final_convergence(self):
        far=alignment_command(.3,-.4,-1.,.3)
        near=alignment_command(.003,-.004,-.01,.3)
        self.assertLessEqual(math.hypot(*far[:2]),.3+1e-12)
        self.assertAlmostEqual(far[0]/far[1],-.75)
        self.assertLess(math.hypot(*near[:2]),math.hypot(*far[:2]))
        self.assertGreaterEqual(far[2],-.65);self.assertLess(far[2],0)
        self.assertEqual(alignment_command(0,0,0,.3),(0,0,0))
    def test_invalid_values_produce_zero_speed(self):
        self.assertEqual(braking_speed(float('nan'),.3,5,.35),0.)
if __name__=='__main__':unittest.main()
