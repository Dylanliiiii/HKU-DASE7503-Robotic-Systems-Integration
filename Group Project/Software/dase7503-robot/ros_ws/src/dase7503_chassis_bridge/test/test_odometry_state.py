import unittest

from dase7503_chassis_bridge.odometry_state import OdometryState, Sample, METRES_PER_COUNT, from_record


def ns(t):return 1_000_000_000+round(t*1e9)
def sample(t, count=0, idle=True, boot=42, legacy=False):
    return Sample(ns(t),10_000_000_000+ns(t),idle,False,(0.,0.,0.) if idle else (.1,0.,0.),
                  None if legacy else (count,)*4,None if legacy else boot)


class OdometryRecoveryTests(unittest.TestCase):
    def moving(self, legacy=False):
        s=OdometryState();s.set_enabled(False,ns(0))
        self.assertTrue(s.accept(sample(0,legacy=legacy),ns(0)))
        s.set_enabled(True,ns(.1))
        self.assertTrue(s.accept(sample(.1,50,False,legacy=legacy),ns(.1)))
        return s

    def test_short_gap_stops_publication_until_disabled_and_settled_then_keeps_distance(self):
        s=self.moving();before=s.x
        s.check_gap(ns(.5));self.assertTrue(s.paused)
        self.assertFalse(s.accept(sample(.6,100,False),ns(.6)))
        self.assertEqual(s.x,before)
        accepted=[]
        for t in (.7,.8,.9,1.,1.1,1.2,1.3):
            s.set_enabled(False,ns(t))
            accepted.append(s.accept(sample(t,100),ns(t)))
        self.assertEqual(accepted,[False]*6+[True])
        self.assertEqual(s.recoveries,1);self.assertFalse(s.failed)
        self.assertAlmostEqual(s.x,100*METRES_PER_COUNT)
        self.assertTrue(s.accept(sample(1.4,110,False),ns(1.4)))
        self.assertAlmostEqual(s.x,110*METRES_PER_COUNT)

    def test_enabled_robot_cannot_resume_after_gap(self):
        s=self.moving()
        for t in (.6,.8,1.,1.2):
            s.set_enabled(True,ns(t))
            self.assertFalse(s.accept(sample(t,100),ns(t)))
        self.assertTrue(s.paused);self.assertEqual(s.recoveries,0)

    def test_settle_requires_continuous_fresh_samples(self):
        s=self.moving();s.set_enabled(False,ns(.6))
        self.assertFalse(s.accept(sample(.6,100),ns(.6)))
        s.set_enabled(False,ns(1.3))
        self.assertFalse(s.accept(sample(1.3,100),ns(1.3)))
        self.assertEqual(s.recoveries,0)

    def test_restart_long_gap_or_missing_counts_do_not_guess_position(self):
        for kind in ('restart','long','legacy'):
            with self.subTest(kind=kind):
                s=self.moving(legacy=kind=='legacy');before=s.x
                t=2.5 if kind=='long' else .6
                s.set_enabled(False,ns(t))
                self.assertFalse(s.accept(sample(t,100,boot=43 if kind=='restart' else 42,
                                                 legacy=kind=='legacy'),ns(t)))
                self.assertTrue(s.failed);self.assertEqual(s.x,before)

    def test_implausible_counts_fail_without_integrating(self):
        s=self.moving();before=s.x
        self.assertFalse(s.accept(sample(.2,100000),ns(.2)))
        self.assertTrue(s.failed);self.assertEqual(s.x,before)

    def test_lift_fault_does_not_discard_wheel_odometry(self):
        r=dict(speed_mm_s=[0]*4,active=False,command=[0]*3,target_mm_s=[0]*4,
               encoder_counts=[0]*4,boot_id=42,fault=True,drive_fault=False,
               received_monotonic_ns=ns(0),received_ros_ns=ns(0)+10_000_000_000)
        self.assertFalse(from_record(r).fault)
        r['drive_fault']=True;self.assertTrue(from_record(r).fault)


if __name__=='__main__':unittest.main()
