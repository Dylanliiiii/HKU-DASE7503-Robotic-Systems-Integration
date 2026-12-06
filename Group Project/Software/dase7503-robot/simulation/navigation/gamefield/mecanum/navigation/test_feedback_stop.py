"""Behavioral checks for odometry-confirmed stopping, without a ROS runtime."""
import ast,math,unittest
from pathlib import Path
from types import SimpleNamespace as N

class FeedbackStopTests(unittest.TestCase):
    def harness(self,moving_until=0,stale=False):
        src=Path(__file__).with_name('sim_rack_mission.py')
        cls=next(n for n in ast.parse(src.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='Mission')
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='stop')
        h=N(now=0.,commands=[],odometry=None)
        def tick(seconds):
            h.now+=seconds
            t=0. if stale else h.now
            h.odometry=N(header=N(stamp=N(sec=int(t),nanosec=int((t-int(t))*1e9))),
                twist=N(twist=N(linear=N(x=.1 if h.now<moving_until else 0.,y=0.),angular=N(z=0.))))
        h.pause=tick
        h.velocity=N(publish=lambda msg:h.commands.append(msg))
        h.nav=N(get_clock=lambda:N(now=lambda:N(nanoseconds=int(h.now*1e9))))
        scope={'math':math,'time':N(monotonic=lambda:h.now),'Twist':lambda:(0,0,0)}
        exec(compile(ast.Module(body=[method],type_ignores=[]),str(src),'exec'),scope)
        return h,lambda:scope['stop'](h)
    def test_waits_for_moving_vehicle_to_settle(self):
        h,stop=self.harness(moving_until=.6);stop()
        self.assertGreaterEqual(h.now,.7)
        self.assertLess(h.now,.85)
        self.assertTrue(all(c==(0,0,0) for c in h.commands))
    def test_already_stopped_vehicle_has_short_confirmation(self):
        h,stop=self.harness();stop()
        self.assertGreaterEqual(h.now,.1);self.assertLess(h.now,.2)
    def test_stale_odometry_cannot_confirm_stop(self):
        h,stop=self.harness(moving_until=.4,stale=True)
        with self.assertRaisesRegex(RuntimeError,'Fresh odometry'):stop()
        self.assertGreaterEqual(h.now,5.)
if __name__=='__main__':unittest.main()
