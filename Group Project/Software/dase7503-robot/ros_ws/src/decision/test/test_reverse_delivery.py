"""D reverse transport, compensated placement, clear-before-turn and open poses."""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from decision.cargo_scene import compose,relative_pose,reorient_loaded_base
from decision.docking import ForwardExit,OpenSpaceDock,StraightDock,anchor_target
from decision.mission_qr import rack_target
from motion_model import simulate
from test_direct_end import mission
from test_operator_control import mission_class

ROOT=Path(__file__).resolve().parents[4]


class ReverseDeliveryTests(unittest.TestCase):
    def test_measured_attachment_keeps_rack_centre_when_base_faces_backwards(self):
        for reference in ([2.1,.25,0.],[1.8,.25,0.],[2.,.4,.1]):
            for attachment in ([.01,0.,0.],[.01404708669,-.00165046904,.00713592352],
                               [.003,.007,-.025],[.017,-.007,.025]):
                heading=math.remainder(reference[2]+math.pi,math.tau)
                new=reorient_loaded_base(reference,heading,attachment)
                before,after=compose(reference,attachment),compose(new,attachment)
                self.assertLess(math.dist(before[:2],after[:2]),1e-12)
                self.assertLess(abs(abs(math.remainder(after[2]-before[2],math.tau))-math.pi),1e-12)
        with self.assertRaises(ValueError):reorient_loaded_base([2.1,.25,0.],math.pi,[.04,0.,0.])
        with self.assertRaises(ValueError):reorient_loaded_base([2.1,.25,0.],.5,[.01,0.,0.])

    def test_d_carries_in_same_heading_then_lowers_and_exits_before_end_turn(self):
        n,plan,actions=mission();actions.attach_mock(n.align_heading,'align_heading')
        n.run(plan)
        calls=actions.mock_calls
        dscan=next(i for i,c in enumerate(calls) if c[0]=='scan_code' and c.args[0]=='RACKD')
        tail=calls[dscan:]
        self.assertFalse(any(c[0]=='align_heading' for c in tail))
        nav=[c.args for c in tail if c[0]=='navigate']
        self.assertEqual(nav,[('transit',[1.2,.1,math.pi]),('drop_approach',[1.85,.25,math.pi])])
        drop=next(c for c in tail if c[0]=='dock' and c.args[0]=='drop')
        self.assertAlmostEqual(drop.args[1][0],2.15)
        self.assertEqual(drop.args[1][1:],[.25,math.pi])
        down=next(i for i,c in enumerate(tail) if c[0]=='run_lift' and c.args[0]=='DOWN')
        self.assertEqual([(c[0],c.args[0]) for c in tail[down:]],
                         [('run_lift','DOWN'),('dock','exit'),('dock','end_scan'),('scan_code','END')])
        self.assertEqual(n.exit_direction,'forward_straight')
        self.assertTrue(tail[-2].kwargs['open_space'])

    def test_forward_exit_keeps_actual_axis_and_cannot_finish_while_moving(self):
        for yaw in (math.pi,math.pi-.04,-math.pi+.04):
            start=[2.12,.25,yaw];c=ForwardExit(start,motion_profile='efficient')
            for progress in (0.,.1,.25,.355):
                command=c.command(compose(start,[progress,0.,0.]))
                self.assertGreaterEqual(command.vx,0.)
                self.assertEqual((command.vy,command.wz),(0.,0.))
            self.assertTrue(command.done)
            self.assertLess(compose(start,[.36,0.,0.])[0],start[0])
            self.assertFalse(c.command(compose(start,[.355,0.,0.]),(.05,0.,0.)).done)
            self.assertFalse(c.command(compose(start,[-.36,0.,0.])).done)
            for delta in ([.1,.026,0.],[.1,0.,.081]):
                with self.assertRaises(RuntimeError):c.command(compose(start,delta))

    def test_real_dock_selects_forward_exit_and_does_not_trust_nominal_map_exit(self):
        cls,env=mission_class();n=cls.__new__(cls)
        env.update(ForwardExit=ForwardExit,anchor_target=anchor_target,compose=compose,
                   Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
        n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6,motion_profile='efficient')
        n.scene=NS(attached=None);n.goal=n.goal_request=None
        n.pose=lambda:(2.11,.24,math.pi-.03);start=(1.,2.,math.pi-.03)
        n.odom_pose=start;n.odom_velocity=(0.,0.,0.);n.odom_sequence=0
        n.exit_direction='forward_straight';n.wait_for=Mock();n.health_problem=lambda:None
        n.set_enabled=Mock();n.settle=Mock();n.publish_stop_velocity=Mock();n.event=Mock()
        n.dock_velocity=NS(publish=Mock());progress=iter((0.,.1,.355))
        def spin(*a,**k):n.odom_pose=compose(start,[next(progress),0.,0.]);n.odom_sequence+=1
        env['rclpy'].spin_once=spin
        n.dock('exit',[1.74,.25,0.])
        self.assertTrue(all(c.args[0].linear.x>=0 and c.args[0].linear.y==c.args[0].angular.z==0.
                            for c in n.dock_velocity.publish.call_args_list))
        begin=n.event.call_args_list[0].kwargs
        self.assertEqual(begin['target_odom'],compose(start,[.36,0.,0.]))

    def test_reverse_plan_rejects_wrong_exit_wrong_rack_and_loaded_half_turn(self):
        source=ROOT/'ros_ws/src/decision/decision/mission.py'
        nodes=[n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef)
               and n.name in ('read_plan','check_pose')]
        env=dict(json=json,math=math,relative_pose=relative_pose,LEGS=('scan','pickup','drop','exit'),rack_target=rack_target)
        exec(compile(ast.Module(body=nodes,type_ignores=[]),str(source),'exec'),env)
        for change in ('exit','rack','heading','staging','turn','mode'):
            plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text());d=plan['racks'][-1]
            if change=='exit':d['exit_direction']='reverse_straight'
            elif change=='rack':d['rack']='E'
            elif change=='heading':d['drop'][2]=math.pi
            elif change=='staging':d['drop_approach'][1]+=.1
            elif change=='turn':d['carry_heading']=0.
            else:d['delivery_mode']='unknown'
            with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(plan)))


class OpenPoseTests(unittest.TestCase):
    def test_open_pose_can_translate_while_turning_but_rack_dock_keeps_alignment_gate(self):
        target=(.1,0.,math.pi)
        normal=StraightDock(target,.22,.55).command((0.,0.,0.))
        open_command=OpenSpaceDock(target,.22,1.2).command((0.,0.,0.))
        self.assertAlmostEqual(normal.vx,0.)
        self.assertGreater(open_command.vx,0.)
        self.assertNotEqual(open_command.wz,0.)

    def test_recorded_d_and_changed_end_heading_converge_with_delay_and_coasting(self):
        plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
        cases=[([1.3368030631,.5633548105,-.0026865365],plan['racks'][-1]['scan'],1.6),
               ([1.3368030631,.5633548105,.0026865365],[1.297,.605,-math.pi],1.6),
               ([1.7980941734,.2466990619,math.pi],plan['end'],1.4)]
        for start,end,angular in cases:
            target=relative_pose(start,end)
            for plant in (dict(acceleration=.6),dict(acceleration=.3,response_time=.16),
                          dict(acceleration=.6,tracking_gain=.65,deadband=.01)):
                result=simulate(OpenSpaceDock(target,.30,angular,motion_profile='efficient'),**plant)
                self.assertTrue(result['done'])
                self.assertLessEqual(math.dist(result['pose'][:2],target[:2]),.012)
                self.assertLessEqual(abs(math.remainder(result['pose'][2]-target[2],math.tau)),.04)
                self.assertLess(math.hypot(*result['velocity'][:2]),.02)
                self.assertLess(abs(result['velocity'][2]),.05)

    def test_loaded_rack_cannot_select_open_pose_controller(self):
        cls,env=mission_class();n=cls.__new__(cls)
        env['anchor_target']=anchor_target
        n.args=NS(motion_profile='efficient');n.goal=n.goal_request=None
        n.wait_for=Mock();n.pose=lambda:(0.,0.,0.);n.odom_pose=(0.,0.,0.)
        n.scene=NS(attached={'rack':'D'})
        with self.assertRaisesRegex(RuntimeError,'empty open'):n.dock('end_scan',[0.,0.,0.],open_space=True)

    def test_open_turn_cap_is_scoped_to_efficient_empty_scan_refinement(self):
        for profile,open_space,leg,kind,linear,angular in [
                ('efficient',True,'scan','open',.30,1.6),
                ('efficient',True,'end_scan','open',.30,1.4),
                ('baseline',True,'end_scan','straight',.22,.55),
                ('efficient',False,'end_scan','straight',.30,.9)]:
            cls,env=mission_class();n=cls.__new__(cls)
            factories={'open':Mock(side_effect=OpenSpaceDock),'straight':Mock(side_effect=StraightDock)}
            env.update(OpenSpaceDock=factories['open'],StraightDock=factories['straight'],anchor_target=anchor_target,
                       Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
            n.args=NS(operator_control=True,linear_speed=.7,angular_speed=1.6,motion_profile=profile)
            n.scene=NS(attached=None);n.goal=n.goal_request=None;n.pose=lambda:(0.,0.,0.)
            n.odom_pose=(0.,0.,0.);n.odom_velocity=(0.,0.,0.);n.odom_sequence=0
            n.wait_for=Mock();n.health_problem=lambda:None;n.set_enabled=Mock();n.settle=Mock()
            n.publish_stop_velocity=Mock();n.event=Mock();n.dock_velocity=NS(publish=Mock())
            env['rclpy'].spin_once=lambda *a,**k:setattr(n,'odom_sequence',n.odom_sequence+1)
            n.dock(leg,[0.,0.,0.],open_space=open_space)
            self.assertEqual(factories[kind].call_args.args[1:3],(linear,angular))


if __name__=='__main__':unittest.main()
