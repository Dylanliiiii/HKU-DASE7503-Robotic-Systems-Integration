"""D passage regressions: alignment before crossing and delayed drive feedback."""
import ast
import copy
import itertools
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from decision.cargo_scene import compose, relative_pose
from decision.docking import StraightDock, SidewaysDock, anchor_target
from test_operator_control import mission_class

ROOT = Path(__file__).resolve().parents[4]


def delayed_passage(start, target):
    controller = SidewaysDock(target,.12,.20,position_tolerance=.008,yaw_tolerance=.025)
    pose=list(start);velocity=[0.,0.,0.];desired=[0.,0.,0.];sent=[0.,0.,0.]
    history=[(pose.copy(),velocity.copy()) for _ in range(6)]
    delay=[[0.,0.,0.] for _ in range(6)];trace=[]
    for step in range(1500):
        if step%5 == 0:
            cmd=controller.command(*history[0]);desired=[cmd.vx,cmd.vy,cmd.wz]
            if cmd.done:return trace,pose
        delay.append(desired.copy());goal=delay.pop(0)
        for axis,accel in enumerate((.6,.6,.8)):
            sent[axis]+=max(-accel*.02,min(accel*.02,goal[axis]-sent[axis]))
            velocity[axis]+=(sent[axis]-velocity[axis])*.02/.10
        c,s=math.cos(pose[2]),math.sin(pose[2])
        pose[0]+=.02*(c*velocity[0]-s*velocity[1])
        pose[1]+=.02*(s*velocity[0]+c*velocity[1]);pose[2]+=.02*velocity[2]
        history.append((pose.copy(),velocity.copy()));history.pop(0)
        trace.append(pose.copy())
    raise AssertionError('Delayed passage did not arrive')


class PassageTests(unittest.TestCase):
    def test_fore_aft_error_is_corrected_before_sideways_for_all_headings(self):
        for heading,sign in itertools.product((0.,.7,-1.8),(-1,1)):
            start=compose((1.,2.,heading),[.035,0.,0.])
            target=compose((1.,2.,heading),[0.,sign*.505,0.])
            c=SidewaysDock(target,.12,.2,position_tolerance=.008,yaw_tolerance=.025)
            cmd=c.command(start)
            self.assertLess(cmd.vx,0.)
            self.assertAlmostEqual(cmd.vy,0.)
            cmd=c.command((1.,2.,heading),(.05,0.,0.))
            self.assertAlmostEqual(cmd.vy,0.,msg='Residual fore/aft speed must settle first')
            cmd=c.command((1.,2.,heading))
            self.assertGreater(sign*cmd.vy,0.)
            # A new drift during the crossing pauses sideways and realigns.
            cmd=c.command(compose((1.,2.,heading),[-.03,sign*.2,0.]))
            self.assertEqual(cmd.phase,'align_before_sideways')
            self.assertAlmostEqual(cmd.vy,0.)

    def test_heading_error_prevents_crossing_and_high_arrival_speed_cannot_finish(self):
        c=SidewaysDock((0.,.505,0.),.12,.2,position_tolerance=.008,yaw_tolerance=.025)
        cmd=c.command((0.,0.,.10))
        self.assertEqual((cmd.vx,cmd.vy),(0.,0.))
        self.assertLess(cmd.wz,0.)
        cmd=c.command((0.,.505,0.),(0.,.10,0.))
        self.assertFalse(cmd.done)
        self.assertEqual((cmd.vx,cmd.vy,cmd.wz),(0.,0.,0.))

    def test_recorded_three_cm_staging_error_does_not_persist_into_passage(self):
        for dx,yaw in itertools.product((-.06,-.03,0.,.03,.06),(-.10,0.,.10)):
            trace,final=delayed_passage((.486+dx,.10,yaw),(.486,.605,0.))
            self.assertLess(math.dist(final[:2],(.486,.605)),.008)
            # Before the leading side reaches the START base, X is corrected.
            crossing=[p for p in trace if .18<=p[1]<=.50]
            self.assertTrue(crossing)
            self.assertLess(max(abs(p[0]-.486) for p in crossing),.012)
            self.assertLess(max(abs(p[2]) for p in crossing),.025)
            self.assertLess(max(p[1] for p in trace)-.605,.012)

    def test_profile_is_scoped_to_stage_and_shift_and_cleared_on_interrupt(self):
        for failure in (None,'scan_stage','scan_shift'):
            cls,env=mission_class();n=cls.__new__(cls)
            n.args=NS(operator_control=True,navigation_only=True)
            n.event=Mock();n.ready=Mock();n.wait_for=Mock();n.set_enabled=Mock();n.settle=Mock()
            n.pose=lambda:(0.,0.,0.);n.scan_code=Mock();n.navigate=Mock()
            profile=dict(linear_mps=.12,angular_radps=.2);seen=[]
            def dock(leg,pose):
                seen.append(leg)
                self.assertEqual(n.scan_passage,profile if leg in ('scan_stage','scan_shift') else None)
                if leg==failure:raise KeyboardInterrupt()
            n.dock=dock
            plan=dict(racks=[dict(rack='D',scan_approach=[.486,.1,0.],scan_shift=[.486,.605,0.],
                                 scan=[.247,.605,0.],scan_passage=profile)])
            if failure:
                with self.assertRaises(KeyboardInterrupt):n.run(plan)
            else:
                n.run(plan);self.assertEqual(seen,['scan_stage','scan_shift','scan'])
            self.assertIsNone(n.scan_passage)

    def test_runtime_selects_passage_controller_and_bounds_only_passage_speeds(self):
        for leg,expected,speed in [('scan_stage','straight',.12),('scan_shift','sideways',.12),('scan','straight',.22)]:
            cls,env=mission_class();n=cls.__new__(cls)
            factories={'straight':Mock(side_effect=StraightDock),'sideways':Mock(side_effect=SidewaysDock)}
            env.update(StraightDock=factories['straight'],SidewaysDock=factories['sideways'],anchor_target=anchor_target,
                       Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
            n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6)
            n.scan_passage=dict(linear_mps=.12,angular_radps=.2)
            n.goal=n.goal_request=None;n.pose=lambda:(0.,0.,0.);n.odom_pose=(0.,0.,0.);n.odom_sequence=0
            n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
            n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
            def spin(*args,**kwargs):n.odom_sequence+=1
            env['rclpy'].spin_once=spin;n.dock(leg,[0.,0.,0.])
            self.assertEqual(factories[expected].call_args.args[1],speed)
            factories['sideways' if expected=='straight' else 'straight'].assert_not_called()

    def test_plan_rejects_unsafe_passage_configuration(self):
        source=ROOT/'ros_ws/src/decision/decision/mission.py'
        nodes=[n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ('read_plan','check_pose')]
        env=dict(json=json,math=math,relative_pose=relative_pose,LEGS=('scan','pickup','drop','exit'),
                 rack_target=lambda rack:('',rack['rack']))
        exec(compile(ast.Module(body=nodes,type_ignores=[]),str(source),'exec'),env)
        plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
        self.assertEqual(env['read_plan'](NS(read_text=lambda:json.dumps(plan))),plan)
        # Keep validating the recoverable old-side D plan as well as the new
        # default opposite face, which no longer configures a narrow passage.
        rack=plan['racks'][-1]
        rack.update(scan_path='staged',scan_approach=[.446,.1,0.],scan_shift=[.446,.605,0.],
                    scan_passage=dict(linear_mps=.12,angular_radps=.2))
        env['read_plan'](NS(read_text=lambda:json.dumps(plan)))
        for value in (-.1,0.,.35,float('nan'),True):
            bad=copy.deepcopy(plan);bad['racks'][-1]['scan_passage']['linear_mps']=value
            with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(bad)))
        bad=copy.deepcopy(plan);bad['racks'][-1]['scan_shift'][0]+=.03
        with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(bad)))


if __name__=='__main__':unittest.main()
