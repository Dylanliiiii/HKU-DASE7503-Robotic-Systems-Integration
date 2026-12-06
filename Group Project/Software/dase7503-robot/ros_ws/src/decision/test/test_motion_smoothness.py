"""Recorded rack regressions and delayed/smoothed short-move checks; no hardware."""
import gzip
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
from decision.cargo_scene import compose
from decision.docking import StraightDock, ReverseExit, RackDock, anchor_target
from test_operator_control import mission_class
from test_live_rack_docking import leg_points


def delayed_move(target, linear=.22, angular=.55, acceleration=.3):
    controller=StraightDock(target,linear,angular)
    pose=[0.,0.,0.];velocity=[0.,0.,0.];desired=[0.,0.,0.];sent=[0.,0.,0.]
    history=[(pose.copy(),velocity.copy()) for _ in range(6)]
    delay=[[0.,0.,0.] for _ in range(6)]
    samples=[]
    for step in range(1000):
        if step%5==0:
            cmd=controller.command(*history[0]);desired=[cmd.vx,cmd.vy,cmd.wz]
            if cmd.done:break
        delay.append(desired.copy());goal=delay.pop(0)
        for axis,accel in enumerate((acceleration,acceleration,.8)):
            sent[axis]+=max(-accel*.02,min(accel*.02,goal[axis]-sent[axis]))
            velocity[axis]+=(sent[axis]-velocity[axis])*.02/.10
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=.02*(c*velocity[0]-s*velocity[1])
        pose[1]+=.02*(s*velocity[0]+c*velocity[1]);pose[2]+=.02*velocity[2]
        history.append((pose.copy(),velocity.copy()));history.pop(0)
        samples.append(pose.copy())
    return cmd.done,step*.02,pose,samples


class ShortMotionTests(unittest.TestCase):
    def test_side_step_brakes_before_recorded_ten_cm_overshoot(self):
        for target in ((0.,.365,0.),(0.,-.475,0.),(.39,0.,0.)):
            done,elapsed,pose,trace=delayed_move(target)
            self.assertTrue(done)
            self.assertLess(elapsed,5.)
            for axis in (0,1):
                if target[axis]:
                    sign=math.copysign(1,target[axis])
                    overshoot=max(sign*p[axis] for p in trace)-abs(target[axis])
                    self.assertLess(overshoot,.015)

    def test_faster_empty_sideways_motion_still_brakes_before_endpoint(self):
        for distance in (.365,.505,-.785):
            done,elapsed,pose,trace=delayed_move((0.,distance,0.),linear=.35,acceleration=.6)
            self.assertTrue(done)
            sign=math.copysign(1,distance)
            self.assertLess(max(sign*p[1] for p in trace)-abs(distance),.02)
            self.assertLess(abs(pose[1]-distance),.012)

    def test_large_heading_correction_does_not_oscillate_through_goal(self):
        done,elapsed,pose,trace=delayed_move((0.,0.,1.24))
        self.assertTrue(done)
        self.assertLess(elapsed,5.)
        self.assertLess(max(p[2] for p in trace)-1.24,.04)

    def test_arrival_does_not_authorize_lift_while_still_moving(self):
        c=StraightDock((0.,0.,0.),fine_center=True,position_tolerance=.007,yaw_tolerance=.025)
        cmd=c.command((0.,0.,0.),(.12,0.,0.))
        self.assertFalse(cmd.done)
        self.assertEqual((cmd.vx,cmd.vy,cmd.wz),(0.,0.,0.))

    def test_all_headings_reverse_without_sideways_or_rotation(self):
        for yaw in (0.,.4,-1.2,math.pi-.03):
            start=(2.4,-.3,yaw);c=ReverseExit(start)
            for progress in (0.,.08,.18,.30,.355):
                cmd=c.command(compose(start,[-progress,0.,0.]))
                self.assertLessEqual(cmd.vx,0.)
                self.assertEqual((cmd.vy,cmd.wz),(0.,0.))
            self.assertTrue(cmd.done)
            with self.assertRaisesRegex(RuntimeError,'without lateral correction'):
                c.command(compose(start,[-.1,.04,0.]))

    def test_recorded_b_no_longer_loses_rack_after_false_yaw_jump(self):
        fixture=Path(__file__).parent/'data/ab_motion_20261125.json.gz'
        with gzip.open(fixture,'rt') as f:cases=json.load(f)
        for case in cases:
            c=RackDock(case['nominal_odom'],case['half_spacing'],case['leg_width'],linear=.20,angular=.45)
            observations=[]
            for f in case['frames']:
                obs=c.observe(f['points'],f['scan_odom'],f['current_odom'],f['stamp'],f['velocity'])
                observations.append(obs)
            self.assertEqual(sum(o.fit is not None for o in observations),len(case['frames']))
            self.assertTrue(any(o.command.done for o in observations))
            if case['rack']=='B':
                yaws=[o.rack_odom[2] for o in observations]
                self.assertLess(max(abs(math.remainder(b-a,math.tau)) for a,b in zip(yaws,yaws[1:])),.10)
            # Prior arrival is never permission to lift without a new leg scan.
            lost=c.observe([],case['frames'][-1]['scan_odom'],case['frames'][-1]['current_odom'],10**20)
            self.assertFalse(lost.command.done)

    def test_inconsistent_corner_heading_is_rejected_without_reseeding(self):
        c=RackDock((.4,0.,0.))
        good=c.observe(leg_points((.4,0.,0.)),(0.,0.,0.),(0.,0.,0.),1)
        bad=c.observe(leg_points((.45,0.,.25)),(0.,0.,0.),(0.,0.,0.),2)
        self.assertIsNone(bad.fit)
        self.assertEqual(c.rack_odom,good.rack_odom)
        self.assertFalse(bad.command.done)


class MissionMotionTests(unittest.TestCase):
    def test_exit_ignores_nominal_map_line_and_anchors_actual_placement_heading(self):
        cls,env=mission_class();n=cls.__new__(cls)
        env.update(ReverseExit=ReverseExit,StraightDock=StraightDock,compose=compose,anchor_target=anchor_target,
                   Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
        n.args=NS(operator_control=True,linear_speed=.4,angular_speed=1.4)
        n.goal=n.goal_request=None;n.pose=lambda:(2.43,-.29,-.06)
        start=(1.,2.,.4);n.odom_pose=start;n.odom_sequence=0
        n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
        n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
        progress=iter((0.,.10,.355))
        def spin(*args,**kwargs):
            n.odom_pose=compose(start,[-next(progress),0.,0.]);n.odom_sequence+=1
        env['rclpy'].spin_once=spin
        n.dock('exit',[2.09,-.40,0.])
        commands=[call.args[0] for call in n.dock_velocity.publish.call_args_list]
        self.assertTrue(all(m.linear.x<=0 and m.linear.y==m.angular.z==0 for m in commands))
        self.assertEqual(n.event.call_args_list[0].kwargs['source'],'actual_drop_heading')

    def test_only_empty_transit_sideways_stages_receive_035_limit(self):
        for leg,attached,expected in [('scan_shift',None,.35),('exit_clear',None,.35),
                                      ('scan',None,.22),('scan_stage',None,.22),('end_scan',None,.22),
                                      ('drop',{'rack':'A'},.22),('scan_shift',{'rack':'A'},.22)]:
            cls,env=mission_class();n=cls.__new__(cls)
            factory=Mock(side_effect=StraightDock)
            env.update(StraightDock=factory,anchor_target=anchor_target,
                       Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
            n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6)
            n.scene=NS(attached=attached);n.goal=n.goal_request=None
            n.pose=lambda:(0.,0.,0.);n.odom_pose=(0.,0.,0.);n.odom_sequence=0
            n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
            n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
            def spin(*args,**kwargs):n.odom_sequence+=1
            env['rclpy'].spin_once=spin;n.dock(leg,[0.,0.,0.])
            self.assertEqual(factory.call_args.args[1],expected)

    def test_boundary_profile_is_scoped_to_the_planned_staging_leg(self):
        for fail in (False,True):
            cls,env=mission_class();n=cls.__new__(cls)
            n.args=NS(operator_control=True,navigation_only=True)
            n.event=Mock();n.ready=Mock();n.wait_for=Mock();n.set_enabled=Mock();n.settle=Mock()
            n.pose=lambda:(0.,0.,0.);n.scan_code=Mock();n.dock=Mock()
            calls=[]
            def navigate(leg,pose):
                distance=getattr(n,'navigation_approach_distance',0.)
                calls.append((leg,distance))
                self.assertEqual(distance,.8 if leg=='scan_approach' else 0.)
                if fail and leg=='scan_approach':raise KeyboardInterrupt()
            n.navigate=navigate
            plan=dict(transit_center=[1.2,.1,0.],racks=[dict(rack='D',scan_approach=[-.04,.1,0.],
                scan_shift=[-.04,.605,0.],scan=[.247,.605,0.],scan_approach_slowdown_m=.8)])
            if fail:
                with self.assertRaises(KeyboardInterrupt):n.run(plan)
            else:n.run(plan)
            self.assertIn(('scan_approach',.8),calls)
            self.assertEqual(n.navigation_approach_distance,0.)

    def test_carry_navigation_disables_planned_yaw_and_restores_limits_on_error(self):
        for fail in (False,True):
            cls,env=mission_class();n=cls.__new__(cls)
            n.scene=NS(attached={'rack':'A'})
            values={'FollowPath.max_vel_theta':1.4,'FollowPath.min_speed_theta':.05}
            def parameter(names,updates=None):
                if updates is not None:values.update(updates)
                return {name:values[name] for name in names}
            n.controller_doubles=parameter;n.goal_yaw_tolerance=Mock(return_value=.08)
            n.halt=Mock();n.event=Mock()
            def navigation(*args):
                self.assertEqual(values,{'FollowPath.max_vel_theta':0.,'FollowPath.min_speed_theta':0.})
                if fail:raise RuntimeError('Nav2 failed')
                return 'arrived'
            n.navigate_with_feedback=navigation
            if fail:
                with self.assertRaises(RuntimeError):n.navigate('drop_approach',[2.15,-.4,0.])
            else:self.assertEqual(n.navigate('drop_approach',[2.15,-.4,0.]),'arrived')
            self.assertEqual(values,{'FollowPath.max_vel_theta':1.4,'FollowPath.min_speed_theta':.05})


if __name__=='__main__':unittest.main()
