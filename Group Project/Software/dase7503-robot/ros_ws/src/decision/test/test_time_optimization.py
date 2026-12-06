"""Timing candidates: rollback, bounded assistance and delayed arrival checks."""
import json
import gzip
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from decision.docking import ApproachResponse, StraightDock, ReverseExit, SidewaysDock, RackDock
from motion_model import simulate, recorded_controller
from test_operator_control import mission_class
from test_live_rack_docking import leg_points



class ParameterTimingTests(unittest.TestCase):
    def setUp(self):
        cls, self.env = mission_class()
        self.n = cls.__new__(cls)
        self.n.args = NS(operator_control=True)
        self.env.update(GetParameters=NS(Request=NS), SetParameters=NS(Request=NS),
                        Parameter=NS, ParameterValue=NS, ParameterType=NS(PARAMETER_DOUBLE=3))
        self.client = NS(wait_for_service=Mock(return_value=True), call_async=Mock())
        self.n.create_client = Mock(return_value=self.client)
        self.n.destroy_client = Mock()
        self.n.result = Mock()

    def test_two_batches_reuse_connection_and_preserve_requested_order(self):
        self.n.result.return_value = NS(values=[NS(type=3,double_value=.7), NS(type=3,double_value=-.7)])
        for _ in range(2):
            self.assertEqual(self.n.controller_doubles(('max','min')), {'max':.7,'min':-.7})
        self.n.create_client.assert_called_once()
        self.assertEqual(self.client.call_async.call_count, 2)
        self.assertEqual(self.client.call_async.call_args.args[0].names, ['max','min'])
        self.n.destroy_client.assert_not_called()

    def test_batch_write_uses_one_request_for_four_axes(self):
        values = {'x_min':-.12,'x_max':.12,'y_min':-.12,'y_max':.12}
        self.n.result.return_value = NS(results=[NS(successful=True) for _ in values])
        self.assertEqual(self.n.controller_doubles(values,values),values)
        self.client.call_async.assert_called_once()
        params = self.client.call_async.call_args.args[0].parameters
        self.assertEqual({p.name:p.value.double_value for p in params},values)

    def test_invalid_reads_and_partial_writes_are_never_accepted(self):
        for values in ([], [NS(type=3,double_value=math.nan)], [NS(type=2,double_value=1.)]):
            self.n.result.return_value = NS(values=values)
            with self.assertRaises(RuntimeError):self.n.controller_doubles(['x'])
        for results in ([],[NS(successful=True), NS(successful=False,reason='refused')]):
            self.n.result.return_value = NS(results=results)
            with self.assertRaises(RuntimeError):self.n.controller_doubles(['x','y'],{'x':1.,'y':2.})

    def test_invalid_values_never_reach_service(self):
        for names, values in (([],None), (['x','x'],None), (['x'],{'x':math.inf}), (['x'],{'y':1.})):
            with self.assertRaises(ValueError):self.n.controller_doubles(names,values)
        self.client.call_async.assert_not_called()

    def test_partial_carry_override_stops_and_restores_entire_batch(self):
        n = self.n
        n.scene = NS(attached={'rack':'A'})
        previous = {'FollowPath.max_vel_theta':1.6,'FollowPath.min_speed_theta':.03}
        n.controller_doubles = Mock(side_effect=[previous,RuntimeError('partial refusal'),previous])
        n.goal_yaw_tolerance = Mock(return_value=.08)
        n.halt, n.event, n.navigate_with_feedback = Mock(), Mock(), Mock()
        with self.assertRaisesRegex(RuntimeError,'partial refusal'):
            n.navigate('transit',[1.2,.1,0.])
        n.halt.assert_called_once()
        n.navigate_with_feedback.assert_not_called()
        self.assertEqual(n.controller_doubles.call_args.args,(previous,previous))
        n.goal_yaw_tolerance.assert_called_with(.08)

    def test_failed_batch_restore_stops_instead_of_advancing(self):
        n = self.n
        n.scene = NS(attached={'rack':'A'})
        previous = {'FollowPath.max_vel_theta':1.6,'FollowPath.min_speed_theta':.03}
        n.controller_doubles = Mock(side_effect=[previous,previous,RuntimeError('restore refused')])
        n.goal_yaw_tolerance = Mock(return_value=.08)
        n.halt, n.event, n.navigate_with_feedback = Mock(), Mock(), Mock()
        with self.assertRaisesRegex(RuntimeError,'restore refused'):n.navigate('transit',[1.2,.1,0.])
        n.halt.assert_called_once()

    def test_task_events_sync_immediately_and_diagnostics_at_most_once_per_second(self):
        n = self.n
        self.env.update(json=json,os=NS(fsync=Mock()))
        n.args.rehearsal = True
        n.log = Mock()
        n.get_logger = Mock(return_value=NS(info=Mock()))
        for i in range(10):
            self.env['time'].monotonic = lambda: i*.05
            n.event('RACK_TRACKING',phase='fine_center')
        self.assertEqual(self.env['os'].fsync.call_count,1)
        n.event('QR_SAVED',label='RACKA')
        n.event('LIFT_REQUEST',operation='UP')
        self.assertEqual(self.env['os'].fsync.call_count,3)
        self.assertEqual(n.log.flush.call_count,12)
        self.env['time'].monotonic = lambda: 2.
        n.event('RACK_TRACKING')
        self.assertEqual(self.env['os'].fsync.call_count,4)

    def test_only_identical_consecutive_navigation_goals_are_merged(self):
        for profile,transit,expected in (('efficient',[1.2,.1,0.],1),
                                         ('efficient',[1.2001,.1,0.],2),
                                         ('baseline',[1.2,.1,0.],2)):
            cls,_=mission_class();n=cls.__new__(cls)
            n.args=NS(operator_control=True,navigation_only=True,motion_profile=profile)
            n.event=Mock();n.ready=Mock();n.wait_for=Mock();n.set_enabled=Mock();n.settle=Mock()
            n.pose=lambda:(0.,0.,0.);n.scan_code=Mock();n.dock=Mock();n.navigate=Mock()
            n.run(dict(transit_center=transit,racks=[dict(rack='A',scan_approach=[1.2,.1,0.],
                        scan_shift=[1.2,.465,0.],scan=[1.053,.465,0.])]))
            approach=[c.args[0] for c in n.navigate.call_args_list if c.args[0]!='return_to_start']
            self.assertEqual(len(approach),expected)
            self.assertEqual(approach[-1],'scan_approach')

    def test_run_entry_forwards_profile_without_touching_hardware(self):
        path=Path(__file__).parents[4]/'scripts/full_mission_remote.py'
        spec=importlib.util.spec_from_file_location('timing_remote',path)
        remote=importlib.util.module_from_spec(spec);spec.loader.exec_module(remote)
        for profile in ('baseline','efficient'):
            with patch('sys.argv',[str(path),'run','--motion-profile',profile]),patch.object(remote.subprocess,'run') as run:
                self.assertEqual(remote.main(),0)
                self.assertTrue(run.call_args.args[0][-1].startswith('DASE_MOTION_PROFILE='+profile+' '))


class ApproachTimingTests(unittest.TestCase):
    def test_boost_requires_sustained_weak_response_and_resets_on_reversal(self):
        response = ApproachResponse('efficient')
        values=[]
        for now in (0., .1, .4, .6):
            response.clock=lambda:now
            values.append(response.speed('along',.025,0.,.9,.20,.20,.007))
        for value in values[:3]:self.assertAlmostEqual(value,.0225)
        self.assertGreater(values[3],values[0])
        self.assertEqual(response.activations,{'along':1})
        self.assertAlmostEqual(response.speed('along',-.025,0.,.9,.20,.20,.007),-.0225)
        self.assertEqual(response.assisted,{})

    def test_tracking_motion_keeps_original_curve(self):
        response=ApproachResponse('efficient')
        for i in range(100):
            response.clock=lambda:i*.1
            cmd=response.speed('along',.02,.025,1.4,.22,.20,.012)
            self.assertAlmostEqual(cmd,StraightDock.braking_speed(.02,1.4,.22,.20,.012))
        self.assertEqual(response.activations,{})

    def test_stopped_time_is_not_counted_as_undertracking_time(self):
        response=ApproachResponse('efficient')
        for now in (0.,.3):
            response.clock=lambda:now
            response.speed('along',.025,0.,.9,.2,.2,.007)
        response.stop()
        response.clock=lambda:10.
        self.assertAlmostEqual(response.speed('along',.025,0.,.9,.2,.2,.007),.0225)
        self.assertEqual(response.activations,{})

    def test_assistance_never_exceeds_existing_braking_distance(self):
        for tolerance in (.007,.008,.012):
            for sign in (-1,1):
                response=ApproachResponse('efficient')
                for i in range(1,120):
                    error=sign*i*.001
                    response.clock=lambda:0.
                    response.speed('along',error,0.,.9,.2,.2,tolerance)
                    response.clock=lambda:1.
                    speed=response.speed('along',error,0.,.9,.2,.2,tolerance)
                    remaining=max(0.,abs(error)-tolerance*.5)
                    self.assertLessEqual(abs(speed)*.25+speed*speed/(2*.2),remaining+1e-12)
                    self.assertLessEqual(abs(speed),.2)

    def test_fine_center_escapes_a_modelled_low_speed_deadband(self):
        results=[]
        for profile in ('baseline','efficient'):
            c=StraightDock((.02,.005,.03),.20,.45,position_tolerance=.007,yaw_tolerance=.025,
                           fine_center=True,motion_profile=profile)
            result=simulate(c,deadband=.01)
            results.append(result)
        self.assertFalse(results[0]['done'])
        self.assertTrue(results[1]['done'])
        self.assertLess(results[1]['seconds'],5.)
        self.assertLessEqual(math.dist(results[1]['pose'][:2],(.02,.005)),.007)

    def test_untrackable_motion_does_not_relax_arrival_or_claim_success(self):
        c=StraightDock((.05,0.,0.),motion_profile='efficient')
        self.assertFalse(simulate(c,tracking_gain=0.,limit_seconds=3.)['done'])
        self.assertTrue(c.response.activations)
        cmd=c.command(c.target,(.05,0.,0.))
        self.assertFalse(cmd.done)
        self.assertEqual((cmd.vx,cmd.vy,cmd.wz),(0.,0.,0.))
        with self.assertRaises(ValueError):c.command(c.target,(math.nan,0.,0.))

    def test_recorded_start_geometry_converges_with_delays_and_coasting(self):
        fixture=json.loads((Path(__file__).parent/'data/timing_starts_20261126.json').read_text())
        for case in fixture['cases']:
            for accel,lag in ((.3,.10),(.6,.16)):
                with self.subTest(rack=case['rack'],leg=case['leg'],accel=accel):
                    c=recorded_controller(case,'efficient')
                    result=simulate(c,acceleration=accel,response_time=lag)
                    self.assertTrue(result['done'])
                    self.assertLess(math.hypot(*result['velocity'][:2]),.002)
                    baseline=simulate(recorded_controller(case,'baseline'),acceleration=accel,response_time=lag)
                    if case['leg']=='exit':
                        # This one-way exit already permits overshoot; include
                        # the old plant's coasting rather than pretend it is zero.
                        self.assertLessEqual(abs(result['pose'][0]+.36),max(.008,abs(baseline['pose'][0]+.36))+1e-9)
                        self.assertEqual(result['pose'][1:], [0.,0.])
                    elif case['narrow_passage']:
                        self.assertEqual(result,baseline)
                    else:
                        self.assertLessEqual(math.dist(result['pose'][:2],case['target'][:2]),c.position_tolerance)
                        self.assertLessEqual(abs(math.remainder(result['pose'][2]-case['target'][2],math.tau)),c.yaw_tolerance)

    def test_assisted_pickup_still_requires_new_leg_geometry(self):
        c=RackDock((.02,0.,0.),motion_profile='efficient')
        first=c.observe(leg_points((.4,0.,0.)),(0.,0.,0.),(0.,0.,0.),1)
        self.assertFalse(first.command.done)
        c.controller.response.slow_since['along']=0.
        c.centering.response.slow_since['along']=0.
        lost=c.observe([],(0.,0.,0.),(.02,0.,0.),2)
        self.assertIsNone(lost.fit)
        self.assertFalse(lost.command.done)
        self.assertEqual(c.controller.response.slow_since,{})
        self.assertEqual(c.centering.response.slow_since,{})
        duplicate=c.observe(leg_points((.02,0.,0.)),(0.,0.,0.),(.02,0.,0.),2)
        self.assertFalse(duplicate.command.done)

    def test_recorded_rack_scans_keep_original_pickup_completion_requirements(self):
        with gzip.open(Path(__file__).parent/'data/ab_motion_20261125.json.gz','rt') as f:
            cases=json.load(f)
        for case in cases:
            c=RackDock(case['nominal_odom'],case['half_spacing'],case['leg_width'],
                       linear=.20,angular=.45,motion_profile='efficient')
            completions=0
            for frame in case['frames']:
                c.controller.response.clock=c.centering.response.clock=lambda:frame['stamp']/1e9
                result=c.observe(frame['points'],frame['scan_odom'],frame['current_odom'],frame['stamp'],frame['velocity'])
                self.assertIsNotNone(result.fit)
                if result.command.done:
                    completions+=1
                    self.assertLessEqual(math.hypot(result.command.along_error,result.command.lateral_error),.007)
                    self.assertLessEqual(abs(result.command.yaw_error),.025)
                    self.assertLessEqual(math.hypot(*frame['velocity'][:2]),.02)
                    self.assertLessEqual(abs(frame['velocity'][2]),.05)
            self.assertGreater(completions,0)

    def test_already_accepted_heading_does_not_keep_rotating_during_translation(self):
        for fine,position,yaw in ((False,.012,.04),(True,.007,.025)):
            c=StraightDock((.1,0.,yaw*.9),fine_center=fine,position_tolerance=position,
                           yaw_tolerance=yaw,motion_profile='efficient')
            command=c.command((0.,0.,0.))
            self.assertEqual(command.wz,0.)
            self.assertFalse(command.done)
            self.assertGreater(math.hypot(command.vx,command.vy),0.)
            outside=c.command((0.,0.,-yaw*.2))
            self.assertGreater(outside.wz,0.)

    def test_quiet_axis_hysteresis_stays_inside_the_existing_tolerance(self):
        response=ApproachResponse('efficient')
        speed=lambda e:response.speed('yaw',e,0.,1.5,.55,.55,.04,.04)
        self.assertEqual(speed(.039),0.)
        self.assertGreater(speed(.041),0.)
        self.assertGreater(speed(.035),0.)
        self.assertEqual(speed(.029),0.)
        self.assertEqual(speed(.039),0.)
        self.assertLess(speed(-.041),0.)

    def test_quiet_translation_axes_cannot_leave_the_radial_goal_unreachable(self):
        for tol in (.007,.012):
            for x in (.6,.72,.9,1.01):
                for y in (.6,.72,.9,1.01):
                    c=StraightDock((x*tol,y*tol,0.),position_tolerance=tol,motion_profile='efficient')
                    command=c.command((0.,0.,0.))
                    if math.hypot(x,y)>1.:
                        self.assertFalse(command.done)
                        self.assertGreater(math.hypot(command.vx,command.vy),0.)
                    else:self.assertTrue(command.done)


if __name__=='__main__':unittest.main()
