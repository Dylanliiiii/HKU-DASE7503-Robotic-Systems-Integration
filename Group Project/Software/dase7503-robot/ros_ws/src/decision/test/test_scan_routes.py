"""Third-round route sequencing, loaded turning and delayed local control."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from decision.cargo_scene import compose,relative_pose
from decision.docking import SidewaysDock,StraightDock,RackDock,anchor_target
from motion_model import simulate
from test_direct_end import mission
from test_operator_control import mission_class
from test_live_rack_docking import leg_points

ROOT=Path(__file__).resolve().parents[4]


class ScanRouteTests(unittest.TestCase):
    def test_abc_merge_preserves_b_aisle_stage_and_d_uses_only_opposite_face(self):
        n,plan,actions=mission();actions.attach_mock(n.align_heading,'align_heading')
        n.run(plan)
        calls=actions.mock_calls
        scan_indices=[i for i,c in enumerate(calls) if c[0]=='scan_code' and c.args[0].startswith('RACK')]
        before=0
        for rack,index in zip(plan['racks'],scan_indices):
            segment=calls[before:index]
            scan=[c for c in segment if c[0]=='dock' and c.args[0]=='scan']
            stages=[c for c in segment if c[0]=='dock' and c.args[0]=='scan_stage']
            self.assertEqual(len(scan),1)
            self.assertEqual(len(stages),1 if rack['rack']=='B' else 0)
            self.assertFalse(any(c[0]=='dock' and c.args[0]=='scan_shift' for c in segment))
            self.assertEqual(scan[0].kwargs.get('sideways',False),rack['rack']!='D')
            before=index+1
        d=plan['racks'][-1];last_scan=scan_indices[-1]
        self.assertEqual(calls[last_scan-2].args,('scan_approach',d['scan_approach']))
        self.assertEqual(calls[last_scan-1].args,('scan',d['scan']))
        self.assertFalse(any(c[0]=='align_heading' and c.args[0]=='carry_heading' for c in calls))
        carry=next(i for i,c in enumerate(calls[last_scan:],last_scan)
                   if c[0]=='navigate' and c.args[0]=='transit')
        self.assertEqual(calls[carry].args,('transit',[1.2,.1,math.pi]))
        self.assertEqual(calls[carry+1].args,('drop_approach',[1.85,.25,math.pi]))
        self.assertTrue(any(c[0]=='run_lift' and c.args[0]=='UP' for c in calls[last_scan:carry]))

    def test_failed_loaded_transit_cannot_start_turn_or_delivery(self):
        n,plan,_=mission()
        def navigate(leg,pose):
            if leg=='transit' and pose[2]==math.pi:raise RuntimeError('center not reached')
        n.navigate.side_effect=navigate
        with self.assertRaisesRegex(RuntimeError,'center not reached'):n.run(plan)
        self.assertNotIn('carry_heading',[c.args[0] for c in n.align_heading.call_args_list])
        self.assertEqual(sum(c.args[0]=='DOWN' for c in n.run_lift.call_args_list),3)

    def test_loaded_turn_is_limited_and_does_not_command_xy(self):
        cls,env=mission_class();n=cls.__new__(cls);factory=Mock(side_effect=StraightDock)
        env.update(StraightDock=factory,anchor_target=anchor_target,
                   Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
        n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6,motion_profile='efficient')
        n.scene=NS(attached={'rack':'D'});n.goal=n.goal_request=None
        n.pose=lambda:(1.2,.1,0.);n.odom_pose=(0.,0.,0.);n.odom_velocity=(0.,0.,0.);n.odom_sequence=0
        n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
        n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
        env['rclpy'].spin_once=lambda *a,**k:setattr(n,'odom_sequence',n.odom_sequence+1)
        n.align_heading('carry_heading',[1.2,.1,0.])
        self.assertEqual(factory.call_args.args[2],.55)
        self.assertTrue(all(c.args[0].linear.x==c.args[0].linear.y==0.
                            for c in n.dock_velocity.publish.call_args_list))

    def test_recorded_abc_starts_reach_final_scan_with_original_tolerances(self):
        starts=[(1.1252479138,.093935165,-.024556183),
                (.4891103812,.1169560395,-.04913496),
                (.9069035205,.0445935832,.0194998475)]
        plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
        for rack,start in zip(plan['racks'],starts):
            target=relative_pose(start,rack['scan'])
            for plant in (dict(acceleration=.6),dict(acceleration=.3,response_time=.16),
                          dict(acceleration=.6,tracking_gain=.65,deadband=.01)):
                c=SidewaysDock(target,.55,.9,motion_profile='efficient')
                result=simulate(c,**plant)
                self.assertTrue(result['done'],(rack['rack'],plant))
                self.assertLessEqual(math.dist(result['pose'][:2],target[:2]),.012)
                self.assertLessEqual(abs(math.remainder(result['pose'][2]-target[2],math.tau)),.04)

    def test_opposite_face_pickup_requires_live_legs_and_reaches_same_lift_offset(self):
        rack=(.772,.605,math.pi);pose=[1.297,.605,math.pi]
        controller=RackDock(rack,linear=.2,angular=.45,motion_profile='efficient')
        for step in range(200):
            observation=controller.observe(leg_points(relative_pose(pose,rack)),pose,pose,step+1)
            self.assertIsNotNone(observation.fit)
            command=observation.command
            if command.done:break
            c,s=math.cos(pose[2]),math.sin(pose[2])
            pose[0]+=.1*(c*command.vx-s*command.vy)
            pose[1]+=.1*(s*command.vx+c*command.vy);pose[2]+=.1*command.wz
        self.assertTrue(command.done)
        self.assertLessEqual(math.dist(pose[:2],(.782,.605)),.007)
        lost=controller.observe([],pose,pose,1000)
        self.assertFalse(lost.command.done)

    def test_half_turns_converge_with_drive_delay_at_empty_and_loaded_limits(self):
        for angle in (math.pi,-math.pi):
            for speed in (.55,.90,1.60):
                c=StraightDock((0.,0.,angle),.22,speed,motion_profile='efficient')
                result=simulate(c,acceleration=.6)
                self.assertTrue(result['done'])
                self.assertLessEqual(abs(math.remainder(result['pose'][2]-angle,math.tau)),.04)
                self.assertEqual(result['pose'][:2],[0.,0.])

    def test_faster_sideways_and_turn_caps_apply_only_to_empty_efficient_motion(self):
        for attached,profile,sideways,expected in (
                (None,'efficient',True,(.55,.90)),(None,'baseline',True,(.35,.55)),
                (None,'efficient',False,(.30,.90)),
                ({'rack':'D'},'efficient',False,(.22,.55))):
            cls,env=mission_class();n=cls.__new__(cls)
            straight=Mock(side_effect=StraightDock);side=Mock(side_effect=SidewaysDock)
            env.update(StraightDock=straight,SidewaysDock=side,anchor_target=anchor_target,
                       Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
            n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6,motion_profile=profile)
            n.scene=NS(attached=attached);n.goal=n.goal_request=None;n.pose=lambda:(0.,0.,0.)
            n.odom_pose=(0.,0.,0.);n.odom_velocity=(0.,0.,0.);n.odom_sequence=0
            n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
            n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
            env['rclpy'].spin_once=lambda *a,**k:setattr(n,'odom_sequence',n.odom_sequence+1)
            n.dock('scan' if sideways else 'drop',[0.,0.,0.],sideways=sideways)
            self.assertEqual((side if sideways else straight).call_args.args[1:3],expected)

    def test_loaded_turn_drift_stops_before_declaring_arrival(self):
        cls,env=mission_class();n=cls.__new__(cls)
        env.update(StraightDock=StraightDock,anchor_target=anchor_target,
                   Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
        n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6,motion_profile='efficient')
        n.scene=NS(attached={'rack':'D'});n.goal=n.goal_request=None;n.pose=lambda:(1.2,.1,0.)
        n.odom_pose=(0.,0.,0.);n.odom_velocity=(0.,0.,0.);n.odom_sequence=0
        n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
        n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
        def spin(*a,**k):n.odom_pose=(.04,0.,0.);n.odom_sequence+=1
        env['rclpy'].spin_once=spin
        with self.assertRaisesRegex(RuntimeError,'drifted'):n.align_heading('carry_heading',[1.2,.1,0.])
        self.assertFalse(n.moving);n.set_enabled.assert_any_call(False)
        self.assertFalse(any(c.args[0]=='HEADING_ARRIVED_STOPPED' for c in n.event.call_args_list))


if __name__=='__main__':unittest.main()
