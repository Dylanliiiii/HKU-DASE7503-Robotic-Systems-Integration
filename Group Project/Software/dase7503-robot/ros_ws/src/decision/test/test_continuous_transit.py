"""Continuous via goals retain waypoint ownership, braking and failure recovery."""
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
import xml.etree.ElementTree as ET

from test_operator_control import mission_class
import test_navigation_recovery


class ContinuousTransitTests(unittest.TestCase):
    def node(self):
        cls,env=mission_class();n=cls.__new__(cls)
        n.args=NS(operator_control=True,motion_profile='efficient')
        n.goal=n.goal_request=n.route_waypoints=None;n.route_generation=1
        n.scene=NS(attached=None);n.pose=lambda:(2.09,.1,0.)
        n.event=Mock();n.halt=Mock()
        return n,env

    def test_empty_aligned_navigation_holds_heading_and_restores_parameters(self):
        for error,profile,locked in ((.10,'efficient',True),(-.10,'efficient',True),
                                     (.16,'efficient',False),(.10,'baseline',False)):
            n,_=self.node();n.args.motion_profile=profile;n.scene=NS(attached=None)
            n.pose=lambda:(1.2,.1,error)
            original={'FollowPath.max_vel_theta':1.6,'FollowPath.min_speed_theta':.05}
            values=dict(original)
            def parameters(names,updates=None):
                if updates is not None:values.update(updates)
                return {k:values[k] for k in names}
            n.controller_doubles=Mock(side_effect=parameters);n.goal_yaw_tolerance=Mock(return_value=.08)
            def navigate(*args):
                self.assertEqual(values,dict.fromkeys(original,0.) if locked else original)
            n.navigate_with_feedback=navigate
            n.navigate('scan_approach',[.446,.1,0.])
            self.assertEqual(values,original)
            self.assertEqual(n.controller_doubles.call_count,3 if locked else 0)

    def test_empty_rotation_override_failure_never_starts_navigation(self):
        n,_=self.node();n.scene=NS(attached=None);n.pose=lambda:(0.,0.,0.)
        original={'FollowPath.max_vel_theta':1.6,'FollowPath.min_speed_theta':.05}
        n.controller_doubles=Mock(side_effect=[original,RuntimeError('refused'),original])
        n.goal_yaw_tolerance=Mock(return_value=.08);n.navigate_with_feedback=Mock()
        with self.assertRaisesRegex(RuntimeError,'refused'):n.navigate('transit',[1.2,.1,0.])
        n.navigate_with_feedback.assert_not_called();n.halt.assert_called_once()
        self.assertEqual(n.controller_doubles.call_args.args,(original,original))

    def test_via_route_is_kept_until_action_finishes_and_cleared_on_interrupt(self):
        n,_=self.node();route=[[1.2,.1,0.],[.45,.1,0.]]
        def navigate(leg,goal):
            self.assertEqual(n.route_waypoints,route)
            self.assertEqual(goal,route[-1]);raise KeyboardInterrupt()
        n.navigate=navigate
        with self.assertRaises(KeyboardInterrupt):n.navigate_route('drop_approach',route)
        self.assertIsNone(n.route_waypoints)

    def test_route_rejects_overlap_and_deduplicates_only_identical_points(self):
        n,_=self.node();n.navigate=Mock();goal=[1.2,.1,0.]
        n.navigate_route('scan_approach',[goal,goal])
        n.navigate.assert_called_once_with('scan_approach',goal)
        n.goal=object()
        with self.assertRaises(RuntimeError):n.navigate_route('scan_approach',[goal,[.45,.1,0.]])
        n.goal=None
        with self.assertRaises(ValueError):n.navigate_route('scan_approach',[[math.nan,.1,0.]])

    def test_loaded_turning_misaligned_or_unlocalized_routes_keep_original_stops(self):
        for start,attached in (((2.09,.1,0.),{'rack':'A'}),((1.578,.465,0.),None),
                               ((2.09,.1,.2),None),(None,None)):
            n,_=self.node();n.pose=lambda:start;n.scene.attached=attached;n.navigate=Mock()
            route=[[1.2,.1,0.],[.45,.1,0.]]
            n.navigate_route('scan_approach',route)
            self.assertEqual([c.args for c in n.navigate.call_args_list],
                             [('transit',route[0]),('scan_approach',route[1])])
            self.assertIsNone(n.route_waypoints)

    def test_passed_waypoints_are_not_restored_by_stale_or_reordered_feedback(self):
        n,_=self.node();route=[[1.2,.1,0.],[2.15,-.4,0.]];n.route_waypoints=route.copy()
        feedback=lambda count:NS(feedback=NS(number_of_poses_remaining=count))
        n.route_feedback(0,route,feedback(1));self.assertEqual(n.route_waypoints,route)
        n.route_feedback(1,route,feedback(1));self.assertEqual(n.route_waypoints,[route[-1]])
        for count in (2,0,-1,3):n.route_feedback(1,route,feedback(count))
        self.assertEqual(n.route_waypoints,[route[-1]])
        n.route_generation=2;n.route_waypoints=route.copy()
        n.route_feedback(1,route,feedback(1));self.assertEqual(n.route_waypoints,route)

    def test_through_action_uses_remaining_route_and_final_result_is_required(self):
        # Reuse the established cancellation/feedback fixture, but invoke the
        # actual through-action branch and real mission success/error checks.
        fixture=test_navigation_recovery.MissionEscapeTests();fixture.setUp();n,goal,finished=fixture.navigation_stub()
        fixture.env['NavigateThroughPoses']=NS(Goal=lambda **kw:NS(**kw))
        route=[[1.2,.1,0.],[2.15,-.4,0.]];n.route_waypoints=route.copy()
        n.navigator_through=NS(send_goal_async=Mock(return_value='goal'))
        original_wait=n.wait_for
        def wait(condition,*args):
            n.route_feedback(n.route_generation,route,NS(feedback=NS(number_of_poses_remaining=1)))
            return original_wait(condition,*args)
        n.wait_for=wait
        finished.result.return_value=NS(status=4,result=NS(error_code=0))
        n.navigate_once('drop_approach',route[-1])
        request=n.navigator_through.send_goal_async.call_args.args[0]
        self.assertEqual([(p.pose.position.x,p.pose.position.y) for p in request.poses],[(1.2,.1),(2.15,-.4)])
        callback=n.navigator_through.send_goal_async.call_args.kwargs['feedback_callback']
        callback(NS(feedback=NS(number_of_poses_remaining=1)))
        finished.result.return_value=NS(status=6,result=NS(error_code=308))
        with self.assertRaises(fixture.blocked):n.navigate_once('drop_approach',route[-1])
        retry=n.navigator_through.send_goal_async.call_args.args[0]
        self.assertEqual(len(retry.poses),1)
        self.assertEqual(retry.poses[0].pose.position.x,2.15)
        self.assertIsNone(n.goal)

    def test_controller_success_without_visiting_via_is_not_mission_success(self):
        fixture=test_navigation_recovery.MissionEscapeTests();fixture.setUp();n,_,finished=fixture.navigation_stub()
        fixture.env['NavigateThroughPoses']=NS(Goal=lambda **kw:NS(**kw))
        n.route_waypoints=[[1.2,.1,0.],[.45,.1,0.]]
        n.navigator_through=NS(send_goal_async=Mock(return_value='goal'))
        finished.result.return_value=NS(status=4,result=NS(error_code=0))
        with self.assertRaisesRegex(RuntimeError,'every via point'):
            n.navigate_once('scan_approach',[.45,.1,0.])
        n.set_enabled.assert_any_call(False)
        self.assertFalse(any(c.args[0]=='NAV_ARRIVED_STOPPED' for c in n.event.call_args_list))

    def test_narrow_boundary_approach_keeps_separate_transit_stop(self):
        for narrow in (False,True):
            n,_=self.node();n.args.navigation_only=True
            n.ready=Mock();n.wait_for=Mock();n.set_enabled=Mock();n.settle=Mock()
            n.pose=lambda:(0.,0.,0.);n.scan_code=Mock();n.dock=Mock()
            n.navigate=Mock();n.navigate_route=Mock()
            rack=dict(rack='D' if narrow else 'B',scan_approach=[.45,.1,0.],scan_shift=[.45,-.375,0.],scan=[.341,-.375,0.])
            if narrow:rack.update(scan_passage={'linear_mps':.12,'angular_radps':.2},scan_approach_slowdown_m=.8)
            n.run(dict(continuous_transit=True,transit_center=[1.2,.1,0.],racks=[rack]))
            self.assertEqual(n.navigate_route.call_count,0 if narrow else 1)
            if narrow:
                self.assertEqual([c.args[0] for c in n.navigate.call_args_list][:2],['transit','scan_approach'])

    def test_via_pruning_runs_every_tick_outside_planner_rate_limit(self):
        root=Path(__file__).parents[4]
        tree=ET.parse(root/'navigation/dase7503_nav/config/full_mission_through_no_recovery.xml')
        sequence=tree.find('.//PipelineSequence')
        self.assertEqual(sequence[0].tag,'RemovePassedGoals')
        self.assertEqual(float(sequence[0].attrib['radius']),.06)
        self.assertIsNone(tree.find('.//RateController/RemovePassedGoals'))
        for forbidden in ('RecoveryNode','BackUp','Spin','Wait'):
            self.assertIsNone(tree.find('.//'+forbidden))


if __name__=='__main__':unittest.main()
