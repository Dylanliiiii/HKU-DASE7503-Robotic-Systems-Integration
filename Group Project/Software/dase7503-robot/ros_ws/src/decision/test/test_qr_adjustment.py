"""Bounded QR search with delayed feedback, real identity/fresh-frame gating."""
import ast
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from camera_scan.parser import parse_payload
from decision.mission_qr import matches, rack_target
from decision.cargo_scene import compose, relative_pose
from decision.docking import QrAdjustment
from test_operator_control import mission_class

PROFILE=dict(wait_seconds=2.,offsets_m=[-.01,-.02,0.,.01,.02,0.],linear_mps=.03)
ROOT=Path(__file__).resolve().parents[4]


def node():
    cls,env=mission_class();n=cls.__new__(cls);now=[100.]
    env.update(QrAdjustment=QrAdjustment,relative_pose=relative_pose,parse_payload=parse_payload,
               qr_matches=matches,stamp_ns=lambda stamp:stamp,
               Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
    env['time'].monotonic=lambda:now[0]
    n.args=NS(operator_control=True,rehearsal=False,qr_timeout=0,skip_qr=False)
    n.event=Mock();n.rack_qr_search=copy.deepcopy(PROFILE)
    n.qr=n.qr_latest=n.qr_expected=None
    n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(now[0]*1e9)))
    n.odom_pose=(1.,2.,.4);n.odom_sequence=0;n.odom_velocity=(0.,0.,0.)
    n.received={'odom':now[0]};n.goal=n.goal_request=None
    n.health_problem=lambda:None;n.set_enabled=Mock();n.publish_stop_velocity=Mock()
    n.dock_velocity=NS(publish=Mock());n.scene=None
    return n,env,now


def observation(text,stamp):
    p=parse_payload(text)
    return NS(header=NS(stamp=stamp),raw_text=text,valid=p.valid,kind=p.kind,
              rack=p.rack,team_token=p.team_token,simulated=False)


class SearchTests(unittest.TestCase):
    def test_fast_valid_qr_wins_at_the_adjustment_boundary_without_motion(self):
        n,env,now=node();n.adjust_for_qr=Mock()
        def wait(condition,seconds,description):
            now[0]+=1.99;self.assertFalse(condition())
            n.adjust_for_qr.assert_not_called()
            now[0]+=.02;n.on_qr(observation('RACKB_AB12',int(now[0]*1e9)))
            self.assertTrue(condition())
        n.wait_for=wait;n.scan_code('RACKB');n.adjust_for_qr.assert_not_called()

    def test_valid_search_frame_is_retained_but_prearrival_and_wrong_codes_are_rejected(self):
        n,env,now=node();moving_stamp=[]
        def adjust(expected,origin,offset,speed):
            self.assertEqual(n.qr_expected,'RACKB');self.assertEqual(offset,-.01)
            n.on_qr(observation('RACKB_AB12',n.qr_since_ns));self.assertIsNone(n.qr)
            n.on_qr(observation('RACKA_AB12',int(now[0]*1e9)));self.assertIsNone(n.qr)
            now[0]+=.5;moving_stamp.append(int(now[0]*1e9))
            n.on_qr(observation('RACKB_AB12',moving_stamp[-1]))
            self.assertEqual(n.qr.header.stamp,moving_stamp[-1])
            # Later detections cannot replace the first accepted observation.
            n.on_qr(observation('RACKB_CD34',moving_stamp[-1]+1))
            self.assertEqual(n.qr.raw_text,'RACKB_AB12')
            now[0]+=.5
        n.adjust_for_qr=Mock(side_effect=adjust)
        def wait(condition,seconds,description):
            now[0]+=2.01;self.assertTrue(condition())
        n.wait_for=wait;n.scan_code('RACKB')
        n.adjust_for_qr.assert_called_once()
        self.assertIsNone(n.qr_expected)
        self.assertEqual(n.event.call_args.kwargs['raw_text'],'RACKB_AB12')

    def test_search_uses_one_fixed_origin_and_stops_after_one_round(self):
        n,env,now=node();origin=n.odom_pose
        def adjust(expected,base,offset,speed):
            self.assertEqual(base,origin);self.assertEqual(speed,.03)
            n.odom_pose=compose(base,[offset,0.,0.]);now[0]+=1.
        n.adjust_for_qr=Mock(side_effect=adjust)
        def wait(condition,seconds,description):
            self.assertEqual(seconds,0)
            for expected_offset in PROFILE['offsets_m']:
                now[0]+=2.01;self.assertFalse(condition())
                self.assertEqual(n.adjust_for_qr.call_args.args[2],expected_offset)
                now[0]+=1.;self.assertFalse(condition())
            now[0]+=2.01;self.assertFalse(condition())
            self.assertEqual(n.adjust_for_qr.call_count,6)
            self.assertEqual(n.odom_pose,list(origin))
            now[0]+=10000.;self.assertFalse(condition())
            self.assertEqual(n.adjust_for_qr.call_count,6)
            n.on_qr(observation('RACKB_AB12',int(now[0]*1e9)));self.assertTrue(condition())
        n.wait_for=wait;n.scan_code('RACKB')
        self.assertEqual(sum(c.args[0]=='QR_ADJUST_EXHAUSTED' for c in n.event.call_args_list),1)

    def test_start_end_loaded_and_missing_odom_remain_stationary(self):
        for expected,attached,missing in [('START',None,False),('END',None,False),('RACKB',{'rack':'B'},False),('RACKB',None,True)]:
            n,env,now=node();n.scene=NS(attached=attached);n.adjust_for_qr=Mock()
            if missing:n.odom_pose=None
            def wait(condition,seconds,description):
                now[0]+=100.;self.assertFalse(condition());n.adjust_for_qr.assert_not_called()
                text=expected+'_AB12' if expected.startswith('RACK') else expected
                n.on_qr(observation(text,int(now[0]*1e9)));self.assertTrue(condition())
            n.wait_for=wait;n.scan_code(expected)
            n.adjust_for_qr.assert_not_called()

    def test_end_search_is_explicit_empty_bounded_and_preserves_new_end_frame(self):
        for attached in (None,{'rack':'D'}):
            n,env,now=node();n.scene=NS(attached=attached)
            n.end_qr_search=dict(wait_seconds=2.,offsets_m=[.02,.03,0.,-.02,-.03,0.],linear_mps=.03)
            origin=n.odom_pose
            def adjust(expected,base,offset,speed):
                self.assertEqual(expected,'END');self.assertEqual(base,origin)
                self.assertLessEqual(abs(offset),.03);self.assertEqual(n.qr_expected,'END')
                now[0]+=.5;n.on_qr(observation('END',int(now[0]*1e9)))
                self.assertIsNotNone(n.qr);now[0]+=.5
            n.adjust_for_qr=Mock(side_effect=adjust)
            def wait(condition,*args):
                now[0]+=2.01;self.assertEqual(condition(),attached is None)
                self.assertEqual(n.adjust_for_qr.call_count,1 if attached is None else 0)
                if attached is not None:
                    n.on_qr(observation('END',n.qr_since_ns));self.assertFalse(condition())
                    now[0]+=.1;n.on_qr(observation('END',int(now[0]*1e9)));self.assertTrue(condition())
            n.wait_for=wait;n.scan_code('END')
            self.assertEqual(n.event.call_args.kwargs['raw_text'],'END')

    def test_search_detection_stops_immediately_then_waits_for_new_rest_feedback(self):
        n,env,now=node();origin=n.odom_pose;n.qr_expected='END';n.qr_since_ns=int(now[0]*1e9)
        calls=[0]
        def spin(*args,**kwargs):
            calls[0]+=1;now[0]+=.1;n.received['odom']=now[0];n.odom_sequence+=1
            n.odom_pose=compose(origin,[.003,0.,0.])
            n.odom_velocity=(.015,0.,0.)
            if calls[0]==2:
                n.on_qr(observation('END',int(now[0]*1e9)))
            if calls[0]>=3:
                n.set_enabled.assert_any_call(False)
                self.assertTrue(n.moving)
                # No nonzero command may be sent after that detection.
                self.assertEqual(n.dock_velocity.publish.call_count,1)
            if calls[0]==4:n.odom_velocity=(0.,0.,0.)
        env['rclpy'].spin_once=spin;n.adjust_for_qr('END',origin,.01,.03)
        self.assertEqual(calls[0],4);self.assertFalse(n.moving)
        self.assertEqual(n.event.call_args.kwargs['reason'],'qr_found')
        self.assertEqual(n.qr.raw_text,'END')

    def test_delayed_decode_from_search_is_not_discarded_after_offset_stop(self):
        n,env,now=node();image_stamp=[]
        def adjust(*args):
            now[0]+=.5;image_stamp.append(int(now[0]*1e9));now[0]+=.5
        n.adjust_for_qr=Mock(side_effect=adjust)
        def wait(condition,*args):
            now[0]+=2.01;self.assertFalse(condition())
            n.on_qr(observation('RACKB_AB12',image_stamp[0]));self.assertTrue(condition())
        n.wait_for=wait;n.scan_code('RACKB')
        self.assertEqual(n.qr.header.stamp,image_stamp[0])

    def test_interrupt_during_adjustment_closes_qr_stage(self):
        n,env,now=node();n.adjust_for_qr=Mock(side_effect=KeyboardInterrupt())
        def wait(condition,*args):now[0]+=2.01;condition()
        n.wait_for=wait
        with self.assertRaises(KeyboardInterrupt):n.scan_code('RACKB')
        self.assertIsNone(n.qr_expected)
        self.assertFalse(any(c.args[0]=='QR_SAVED' for c in n.event.call_args_list))

    def test_actual_motion_method_stops_and_disables_on_interrupt_or_drift(self):
        for drift in (False,True):
            n,env,now=node();origin=n.odom_pose
            def spin(*args,**kwargs):
                if not drift:raise KeyboardInterrupt()
                n.odom_pose=compose(origin,[.031,0.,0.]);n.odom_sequence+=1
            env['rclpy'].spin_once=spin
            with self.assertRaises(RuntimeError if drift else KeyboardInterrupt):
                n.adjust_for_qr('RACKB',origin,.01,.03)
            self.assertFalse(n.moving);n.publish_stop_velocity.assert_called()
            self.assertEqual(n.set_enabled.call_args.args,(False,))

    def test_missing_odom_pauses_and_new_stationary_feedback_allows_completion(self):
        n,env,now=node();origin=n.odom_pose;calls=[0]
        def spin(*args,**kwargs):
            calls[0]+=1;n.odom_sequence+=1
            if calls[0]==1:
                now[0]+=1.
            elif calls[0]==2:
                n.dock_velocity.publish.assert_not_called();n.publish_stop_velocity.assert_called()
                n.received['odom']=now[0]
            else:
                n.odom_pose=compose(origin,[.01,0.,0.])
        env['rclpy'].spin_once=spin;n.adjust_for_qr('RACKB',origin,.01,.03)
        commands=[c.args[0] for c in n.dock_velocity.publish.call_args_list]
        self.assertTrue(any(c.linear.x>0 for c in commands))
        self.assertTrue(all(c.linear.y==0 and c.angular.z==0 for c in commands))
        self.assertEqual(n.set_enabled.call_args.args,(False,))

    def test_nav_ownership_prevents_any_qr_movement(self):
        n,env,now=node();n.goal=object()
        with self.assertRaisesRegex(RuntimeError,'Nav2'):n.adjust_for_qr('RACKB',n.odom_pose,.01,.03)
        n.set_enabled.assert_not_called()


class MotionTests(unittest.TestCase):
    def test_two_cm_search_stays_bounded_with_feedback_and_actuation_delay(self):
        self.check_delayed_search(PROFILE['offsets_m'],False,.023)

    def test_end_three_cm_search_stays_bounded_and_returns_to_fixed_origin(self):
        self.check_delayed_search([.02,.03,0.,-.02,-.03,0.],True,.033)

    def check_delayed_search(self,offsets,end_search,maximum_allowed):
        for heading in (0.,.8,-2.):
            origin=(1.,2.,heading);pose=list(origin);velocity=sent=0.;delay=[0.]*6
            history=[(pose.copy(),(0.,0.,0.)) for _ in range(6)]
            maximum=0.
            for offset in offsets:
                ctrl=QrAdjustment(origin,offset,end_search=end_search);desired=0.
                for step in range(600):
                    if step%5==0:
                        command=ctrl.command(*history[0]);desired=command.vx
                        self.assertEqual((command.vy,command.wz),(0.,0.))
                        if command.done:break
                    delay.append(desired);goal=delay.pop(0)
                    sent+=max(-.6*.02,min(.6*.02,goal-sent))
                    velocity+=(sent-velocity)*.02/.10
                    pose[0]+=.02*math.cos(heading)*velocity;pose[1]+=.02*math.sin(heading)*velocity
                    history.append((pose.copy(),(velocity,0.,0.)));history.pop(0)
                    maximum=max(maximum,abs(relative_pose(origin,pose)[0]))
                self.assertTrue(command.done)
                self.assertLessEqual(abs(relative_pose(origin,pose)[0]-offset),.003)
            self.assertLessEqual(maximum,maximum_allowed)
            self.assertLessEqual(math.dist(origin[:2],pose[:2]),.003)

    def test_extra_centimetre_requires_explicit_end_and_keeps_drift_checks(self):
        with self.assertRaises(ValueError):QrAdjustment((0.,0.,0.),.03)
        for offset in (-.0301,.0301):
            with self.assertRaises(ValueError):QrAdjustment((0.,0.,0.),offset,end_search=True)
        ctrl=QrAdjustment((0.,0.,0.),.03,end_search=True)
        self.assertTrue(ctrl.command((.03,0.,0.)).done)
        for pose in ((.0401,0.,0.),(-.0401,0.,0.),(.02,.0081,0.),(.02,0.,.0401)):
            with self.assertRaises(RuntimeError):ctrl.command(pose)
        with self.assertRaises(RuntimeError):QrAdjustment((0.,0.,0.),.02).command((.0301,0.,0.))

    def test_mission_only_selects_three_cm_controller_for_end(self):
        for expected in ('END','RACKA'):
            n,env,now=node();origin=n.odom_pose
            def spin(*args,**kwargs):
                n.odom_pose=compose(origin,[.03,0.,0.]);n.odom_sequence+=1
            env['rclpy'].spin_once=spin
            if expected=='END':n.adjust_for_qr(expected,origin,.03,.03)
            else:
                with self.assertRaises(ValueError):n.adjust_for_qr(expected,origin,.03,.03)
                n.set_enabled.assert_not_called()

    def test_scan_cannot_resume_while_wheels_are_moving(self):
        ctrl=QrAdjustment((0.,0.,0.),.01)
        c=ctrl.command((.01,0.,0.),(.02,0.,0.))
        self.assertFalse(c.done);self.assertEqual(c.vx,0.)

    def test_plan_rejects_unbounded_repeated_or_fast_search(self):
        source=ROOT/'ros_ws/src/decision/decision/mission.py'
        nodes=[n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ('read_plan','check_pose')]
        env=dict(json=json,math=math,relative_pose=relative_pose,LEGS=('scan','pickup','drop','exit'),rack_target=rack_target)
        exec(compile(ast.Module(body=nodes,type_ignores=[]),str(source),'exec'),env)
        plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
        env['read_plan'](NS(read_text=lambda:json.dumps(plan)))
        for key,value in [('offsets_m',[.01]*7+[0]),('offsets_m',[.01]),('offsets_m',[-.02,.02,0]),
                          ('offsets_m',[.031,0]),('offsets_m',[float('nan'),0]),('offsets_m',[]),
                          ('linear_mps',.35),('wait_seconds',0.),('wait_seconds',True)]:
            bad=copy.deepcopy(plan);bad['rack_qr_search'][key]=value
            with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(bad)))
            bad=copy.deepcopy(plan);bad['end_qr_search'][key]=value
            with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(bad)))
        bad=copy.deepcopy(plan);bad['rack_qr_search']['offsets_m']=[.03,0.]
        with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(bad)))
        allowed=copy.deepcopy(plan);allowed['end_qr_search']['offsets_m']=[.03,0.]
        env['read_plan'](NS(read_text=lambda:json.dumps(allowed)))


if __name__=='__main__':unittest.main()
