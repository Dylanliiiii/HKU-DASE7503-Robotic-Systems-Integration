"""Escape geometry and actual mission retry/cancel/START sequencing regressions."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from decision.navigation_recovery import RetreatPlanner, grid_free, inside
from decision.cargo_scan import carried_leg_point
from decision.cargo_scene import CargoScene, compose, relative_pose
from decision.docking import RackDock
from test_operator_control import mission_class
from test_live_rack_docking import leg_points

BODY = [[.14,.095],[.14,-.095],[-.115,-.095],[-.115,.095]]
ROOT = Path(__file__).resolve().parents[4]


def scan_with_wall(front=.24, rear=-1., right=-1., left=1.):
    # Ray-cast four finite walls, using the real forward laser offset.
    origin=.1209
    ranges=[]
    for i in range(720):
        angle=-math.pi+i*math.tau/720
        c,s=math.cos(angle),math.sin(angle)
        distances=[]
        if abs(c)>1e-12:
            distances += [(x-origin)/c for x in (front,rear) if (x-origin)/c>0]
        if abs(s)>1e-12:
            distances += [y/s for y in (left,right) if y/s>0]
        ranges.append(min(distances))
    return NS(ranges=ranges, angle_min=-math.pi, angle_increment=math.tau/720,
              range_min=.02,range_max=8.,header=NS(stamp=1))


def free_grid():
    return NS(info=NS(width=200,height=200,resolution=.01,
        origin=NS(position=NS(x=-1.,y=-1.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[0]*40000)


class EscapeGeometryTests(unittest.TestCase):
    def test_recognized_load_return_is_not_an_external_obstacle_but_stays_occluded(self):
        state={'attached':{'relative_pose':[0.,0.,0.]},
               'leg_half_spacing':[.06125,.1965], 'carried_leg_radius':.0275}
        scan=scan_with_wall(front=1.)
        point=(.065,.195)
        angle=math.atan2(point[1],point[0]-.1209)
        index=round((angle-scan.angle_min)/scan.angle_increment)
        scan.ranges[index]=math.hypot(point[0]-.1209,point[1])
        loaded=[[-.115,-.185],[.14,-.185],[.14,.185],[-.115,.185]]
        old=RetreatPlanner(scan,loaded)
        new=RetreatPlanner(scan,loaded,cargo_state=state)
        self.assertTrue(any(inside(p,old.polygon((0.,0.))) for p in old.points))
        self.assertFalse(any(inside(p,new.polygon((0.,0.))) for p in new.points))
        self.assertEqual(new.carried_leg_returns,1)
        # A masked hit is not a free ray: anything beyond that leg is unknown.
        a=scan.angle_min+index*scan.angle_increment
        behind=(.1209+.4*math.cos(a),.4*math.sin(a))
        self.assertFalse(new.visible(behind))

    def test_leg_classifier_respects_load_offset_rotation_and_detachment(self):
        state={'attached':{'relative_pose':[.02,-.01,.3]},
               'leg_half_spacing':[.06125,.1965], 'carried_leg_radius':.0275}
        leg=compose(state['attached']['relative_pose'],[.06125,.1965,0.])[:2]
        self.assertTrue(carried_leg_point(leg,state))
        outside=compose(state['attached']['relative_pose'],[.06125,.1965+.028,0.])[:2]
        self.assertFalse(carried_leg_point(outside,state))
        self.assertFalse(carried_leg_point(leg,{**state,'attached':None}))

    def test_c_incident_removes_self_endpoints_without_authorizing_blind_retreat(self):
        fixture=json.loads((Path(__file__).parent/'data/c_loaded_recovery_20261125.json').read_text())
        state=fixture['scene']
        self.assertEqual(len(fixture['frames']),6)
        for frame in fixture['frames']:
            scan=NS(**{**frame,'ranges':[r if r is not None else math.nan for r in frame['ranges']]})
            old=RetreatPlanner(scan,state['footprint'])
            new=RetreatPlanner(scan,state['footprint'],cargo_state=state)
            blockers=[p for p in old.points if inside(p,old.polygon((0.,0.))) and carried_leg_point(p,state)]
            self.assertGreaterEqual(len(blockers),12)
            self.assertTrue(all(p not in new.points for p in blockers))
            # All unclassified external returns are still collision inputs.
            self.assertTrue(all(p in new.points for p in old.points if not carried_leg_point(p,state)))
            self.assertIsNone(new.choose(.08,lambda poly:True))
            self.assertTrue(new.diagnostic()['candidates'])

    def test_front_obstacle_allows_only_clear_reverse(self):
        planner=RetreatPlanner(scan_with_wall(),BODY)
        self.assertEqual(planner.choose(.08,lambda poly: True),(-.08,0.))
        self.assertFalse(planner.clear((.12,0.),lambda poly: True))

    def test_right_side_retreat_increases_clearance_from_left_rack(self):
        planner=RetreatPlanner(scan_with_wall(front=1.,left=.15),BODY)
        self.assertEqual(planner.choose(.08,lambda poly: True),(0.,-.08))

    def test_rear_obstacle_rejects_reverse_even_when_front_is_close(self):
        planner=RetreatPlanner(scan_with_wall(rear=-.18),BODY)
        self.assertFalse(planner.clear((-.08,0.),lambda poly: True))

    def test_nan_inf_zero_and_blind_rear_never_authorize_reverse(self):
        for invalid in (float('nan'),float('inf'),0.):
            scan=scan_with_wall()
            for i in list(range(0,90))+list(range(630,720)):
                scan.ranges[i]=invalid
            self.assertFalse(RetreatPlanner(scan,BODY).clear((-.08,0.),lambda poly: True))

    def test_carried_load_and_offset_are_included(self):
        scan=scan_with_wall(front=1.,right=-.26,left=.26)
        self.assertTrue(RetreatPlanner(scan,BODY).clear((0.,.08),lambda poly: True))
        loaded=[[.14,.20],[.14,-.20],[-.115,-.20],[-.115,.20]]
        self.assertFalse(RetreatPlanner(scan,loaded).clear((0.,.08),lambda poly: True))

    def test_static_obstacles_unknown_and_map_edge_block_whole_footprint(self):
        grid=free_grid()
        self.assertTrue(grid_free(grid,(0.,0.,0.),BODY))
        grid.data[100*200+110]=100
        self.assertFalse(grid_free(grid,(0.,0.,0.),BODY))
        grid.data[100*200+110]=-1
        self.assertFalse(grid_free(grid,(0.,0.,0.),BODY))
        self.assertFalse(grid_free(grid,(.95,0.,0.),BODY))
        self.assertFalse(grid_free(None,(0.,0.,0.),BODY))
        planner=RetreatPlanner(scan_with_wall(),BODY)
        self.assertIsNone(planner.choose(.08,lambda poly: grid_free(grid,(0.,0.,0.),poly)))

    def test_lidar_span_does_not_override_ruler_geometry(self):
        plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
        scene=CargoScene(plan['scene'])
        geometry=scene.record_rack_geometry('A',[.06125,.194])
        self.assertEqual(geometry['rack_half_size'],[.075,.185])
        self.assertEqual(geometry['observed_leg_half_spacing'],[.06125,.194])
        scene.pickup('A',plan['racks'][0]['pickup'])
        state=scene.snapshot()
        self.assertEqual(state['leg_half_spacing'],[.06125,.194])
        self.assertAlmostEqual(max(abs(y) for x,y in state['footprint']),.185)

    def test_measured_plan_start_and_physical_scan_gap(self):
        plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
        self.assertAlmostEqual(plan['start_pose'][2],math.pi/4)
        self.assertEqual(plan['start_departure_yaw'],0.)
        self.assertEqual(plan['scene']['rack_half_size'],[.075,.185])
        self.assertAlmostEqual(2*plan['scene']['leg_half_spacing'][1]-plan['scene']['leg_width'],.315)
        self.assertEqual(plan['scene']['transit_rack_margin_m'],.01)
        for rack in plan['racks']:
            self.assertAlmostEqual(relative_pose(rack['scan'],rack['pickup'])[0]-.075-.14,
                                   {'A':.26,'B':.34,'C':.31,'D':.31}[rack['rack']])


class MissionEscapeTests(unittest.TestCase):
    def setUp(self):
        cls,self.env=mission_class()
        self.node=cls.__new__(cls)
        self.node.args=NS(operator_control=True,feedback_retries=2)
        self.node.navigation_recovery={'attempts':2,'distance_m':.08,'speed_mps':.04,'stalled_seconds':3.}
        self.node.event=Mock()
        self.node.retreat_for_navigation=Mock(return_value=True)
        self.node.refresh_before_replan=Mock()
        self.blocked=self.env['NavigationBlocked']

    def test_first_planner_failure_refreshes_and_retries_same_goal_without_retreat(self):
        self.node.navigate_once=Mock(side_effect=[self.blocked('208'),'arrived'])
        goal=[1.,0.,0.]
        self.assertEqual(self.node.navigate_with_feedback('transit',goal),'arrived')
        self.assertEqual([c.args for c in self.node.navigate_once.call_args_list],
                         [('transit',goal,False)]*2)
        self.node.refresh_before_replan.assert_called_once()
        self.node.retreat_for_navigation.assert_not_called()

    def test_retreat_only_after_both_stationary_replans_fail(self):
        n=self.node
        order=[]
        n.refresh_before_replan.side_effect=lambda *args:order.append('refresh')
        n.retreat_for_navigation.side_effect=lambda *args:order.append('retreat') or True
        n.navigate_once=Mock(side_effect=[self.blocked('208')]*3+['arrived'])
        self.assertEqual(n.navigate_with_feedback('drop_approach',[2.3,.4,0.]),'arrived')
        self.assertEqual(order,['refresh','refresh','retreat'])
        self.assertEqual(n.navigate_once.call_count,4)

    def test_recovery_budget_is_bounded(self):
        self.node.navigate_once=Mock(side_effect=self.blocked('blocked'))
        with self.assertRaises(self.blocked):
            self.node.navigate_with_feedback('transit',[1.,0.,0.])
        self.assertEqual(self.node.retreat_for_navigation.call_count,2)
        self.assertEqual(self.node.refresh_before_replan.call_count,2)
        self.assertEqual(self.node.navigate_once.call_count,5)

    def test_unsafe_retreat_does_not_reissue_goal(self):
        self.node.navigate_once=Mock(side_effect=self.blocked('blocked'))
        self.node.retreat_for_navigation.return_value=False
        with self.assertRaisesRegex(self.blocked,'no verified free retreat'):
            self.node.navigate_with_feedback('transit',[1.,0.,0.])
        self.assertEqual(self.node.navigate_once.call_count,3)
        self.node.retreat_for_navigation.assert_called_once()

    def test_navigation_without_recovery_config_still_fails_directly(self):
        self.node.navigation_recovery={}
        self.node.navigate_once=Mock(side_effect=self.blocked('208'))
        with self.assertRaises(self.blocked):
            self.node.navigate_with_feedback('transit',[1.,0.,0.])
        self.node.navigate_once.assert_called_once()
        self.node.refresh_before_replan.assert_not_called()
        self.node.retreat_for_navigation.assert_not_called()

    def test_hardware_fault_and_operator_stop_never_trigger_recovery(self):
        for exc in (RuntimeError('board fault'), KeyboardInterrupt()):
            self.node.navigate_once=Mock(side_effect=exc)
            with self.assertRaises(type(exc)):
                self.node.navigate_with_feedback('transit',[1.,0.,0.])
            self.node.retreat_for_navigation.assert_not_called()
            self.node.refresh_before_replan.assert_not_called()

    def test_refresh_waits_stopped_for_new_scans_and_feedback_without_motion(self):
        n=self.node
        n.goal=n.goal_request=None
        n.publish_stop_velocity=Mock()
        n.set_enabled=Mock()
        n.event=Mock()
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=100))
        n.health_problem=lambda:None
        n.received={}
        n.latest_scan=None
        n.idle=lambda:True
        n.pose=lambda:(1.6,.1,.3)
        n.scan_odom_pose=lambda *args,**kwargs:(0.,0.,0.)
        n.stamp_fresh=lambda *args:True
        now=[0.]
        self.env['time'].monotonic=lambda:now[0]
        self.env['stamp_ns']=lambda stamp:stamp
        def spin(*args,**kwargs):
            now[0]+=.1
            self.assertLess(now[0],3.)
            # Old scan and missing wheel feedback must not start the dwell.
            n.latest_scan=NS(header=NS(stamp=99 if now[0]<.4 else 100+round(now[0]*100)))
            n.received.update(odom=now[0],scan=now[0])
            if now[0]>.6:
                n.received['wheels']=now[0]
        self.env['rclpy'].spin_once=spin
        type(n).refresh_before_replan(n,'drop_approach','208',1)
        self.assertGreaterEqual(now[0],1.7)
        self.assertTrue(n.publish_stop_velocity.called)
        self.assertFalse(n.moving)
        self.assertEqual([c.args for c in n.set_enabled.call_args_list],[(False,)])
        self.assertEqual(n.event.call_args.args[0],'NAV_REPLAN_READY')
        self.assertGreaterEqual(n.event.call_args.kwargs['fresh_scans'],3)

    def test_refresh_retains_scan_until_delayed_tf_arrives_without_resetting_dwell(self):
        n=self.node
        n.goal=n.goal_request=None
        n.publish_stop_velocity=Mock();n.set_enabled=Mock()
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=1_000_000_000))
        n.health_problem=lambda:None
        n.idle=lambda:True
        n.pose=lambda:(0.,0.,0.)
        n.latest_scan=None;n.received={}
        now=[1.];queried=[]
        self.env['time'].monotonic=lambda:now[0]
        self.env['stamp_ns']=lambda stamp:stamp
        n.stamp_fresh=lambda stamp,limit:0 <= now[0]-stamp/1e9 <= limit
        def scan_tf(scan, end=False):
            queried.append(scan.header.stamp)
            # 100 ms acquisition plus normal odometry callback lag.
            return (0.,0.,0.) if now[0]-scan.header.stamp/1e9 >= .15 else None
        n.scan_odom_pose=scan_tf
        def spin(*args,**kwargs):
            now[0]+=.05
            self.assertLess(now[0],3.,'New scans must not starve pending scan TF')
            stamp=round((int((now[0]+1e-6)*10)/10)*1e9)
            n.latest_scan=NS(header=NS(stamp=stamp))
            n.received.update(wheels=now[0],odom=now[0],scan=now[0])
        self.env['rclpy'].spin_once=spin
        type(n).refresh_before_replan(n,'transit','stalled',1)
        self.assertGreaterEqual(now[0],2.)
        self.assertLess(now[0],2.5)
        self.assertGreater(len(queried),len(set(queried)))
        self.assertEqual(n.event.call_args.args[0],'NAV_REPLAN_READY')
        self.assertEqual([c.args for c in n.set_enabled.call_args_list],[(False,)])

    def test_refresh_rejects_active_nav_action(self):
        n=self.node
        n.goal=object();n.goal_request=None
        with self.assertRaisesRegex(RuntimeError,'refresh forbidden'):
            type(n).refresh_before_replan(n,'transit','208',1)

    def test_refresh_does_not_treat_repeated_identical_scan_as_new_observations(self):
        n=self.node
        n.goal=n.goal_request=None
        n.publish_stop_velocity=Mock();n.set_enabled=Mock()
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=100))
        n.health_problem=lambda:None
        n.idle=lambda:True
        n.pose=lambda:(0.,0.,0.)
        n.scan_odom_pose=lambda *args,**kwargs:(0.,0.,0.)
        n.stamp_fresh=lambda *args:True
        n.latest_scan=NS(header=NS(stamp=101))
        n.received={}
        now=[0.]
        self.env['time'].monotonic=lambda:now[0]
        self.env['stamp_ns']=lambda stamp:stamp
        def spin(*args,**kwargs):
            now[0]+=.2
            n.received.update(wheels=now[0],odom=now[0],scan=now[0])
            if now[0]>2.:
                raise KeyboardInterrupt()
        self.env['rclpy'].spin_once=spin
        with self.assertRaises(KeyboardInterrupt):
            type(n).refresh_before_replan(n,'drop_approach','208',1)
        self.assertFalse(any(c.args[0]=='NAV_REPLAN_READY' for c in n.event.call_args_list))
        self.assertEqual([c.args for c in n.set_enabled.call_args_list],[(False,)])

    def test_fault_while_refreshing_never_reissues_navigation(self):
        n=self.node
        n.navigate_once=Mock(side_effect=self.blocked('208'))
        n.refresh_before_replan.side_effect=RuntimeError('board fault')
        with self.assertRaisesRegex(RuntimeError,'board fault'):
            n.navigate_with_feedback('transit',[1.,0.,0.])
        n.navigate_once.assert_called_once()
        n.retreat_for_navigation.assert_not_called()

    def test_start_scan_then_clockwise_alignment_then_navigation(self):
        n=self.node
        n.args.navigation_only=True
        n.ready=Mock()
        n.wait_for=Mock()
        n.set_enabled=Mock()
        n.settle=Mock()
        n.pose=lambda:(0.,0.,math.pi/4)
        calls=[]
        n.scan_code=lambda code:calls.append(('scan',code))
        n.align_heading=lambda leg,pose:calls.append(('align',leg,pose))
        n.navigate=lambda leg,pose:calls.append(('nav',leg,pose))
        n.run({'racks':[{'rack':'A','scan':[1.,0.,0.]}],'start_departure_yaw':0.})
        self.assertEqual(calls[:3],[('scan','START'),('align','start_departure',[0.,0.,0.]),('nav','scan',[1.,0.,0.])])

    def retreat_stub(self, obstacle_after_start=False, stale_first=False):
        n=self.node
        n.goal=n.goal_request=None
        n.args.laser_x,n.args.laser_y,n.args.laser_yaw=.1209,0.,0.
        n.publish_stop_velocity=Mock()
        n.set_enabled=Mock()
        n.wait_for=Mock()
        n.idle=Mock(return_value=True)
        n.health_problem=lambda:None
        n.scene=NS(snapshot=lambda:{'footprint':BODY})
        n.navigation_grid=free_grid()
        n.pose=lambda:n.odom_pose
        n.scan_odom_pose=lambda scan,end=False:n.odom_pose
        n.dock_velocity=NS(publish=Mock())
        n.received={'odom':1000.}
        n.stamp_fresh=lambda *args:True
        n.odom_pose=(0.,0.,0.)
        n.latest_scan=None
        self.env.update(RetreatPlanner=RetreatPlanner, grid_free=grid_free,
                        compose=compose, relative_pose=__import__('decision.cargo_scene',fromlist=['relative_pose']).relative_pose,
                        stamp_ns=lambda value:value,
                        Twist=lambda:NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))
        tick=[0]
        def spin(*args,**kwargs):
            tick[0]+=1
            self.assertLess(tick[0],12)
            if stale_first and tick[0]==1:
                return
            i=tick[0]-(1 if stale_first else 0)
            x=-min(.08,.01*(i-1))
            n.odom_pose=(x,0.,0.)
            n.latest_scan=scan_with_wall(front=.24-x,rear=(-.14 if obstacle_after_start and i>1 else -1.)-x)
            n.latest_scan.header.stamp=tick[0]
        self.env['rclpy'].spin_once=spin
        return n

    def test_retreat_executes_short_straight_motion_and_always_stops(self):
        n=self.retreat_stub(stale_first=True)
        # Exercise the real method, replacing the per-test Mock.
        method=type(n).retreat_for_navigation
        self.assertTrue(method(n,'transit','blocked',1))
        outputs=[call.args[0] for call in n.dock_velocity.publish.call_args_list]
        self.assertTrue(outputs)
        self.assertTrue(all(-.04 <= msg.linear.x < 0. and msg.linear.y==msg.angular.z==0. for msg in outputs))
        self.assertLessEqual(abs(n.odom_pose[0]),.08)
        n.set_enabled.assert_called_with(False)
        self.assertFalse(n.moving)

    def test_new_obstacle_during_retreat_stops_without_replan_permission(self):
        n=self.retreat_stub(obstacle_after_start=True)
        self.assertFalse(type(n).retreat_for_navigation(n,'transit','blocked',1))
        n.set_enabled.assert_called_with(False)
        self.assertEqual(n.dock_velocity.publish.call_count,1)
        self.assertFalse(n.moving)

    def navigation_stub(self):
        n=self.node
        n.args.nav_timeout=0
        n.odom_pose=(0.,0.,0.)
        n.bridge={'motion_enabled':True}
        n.set_enabled=Mock()
        n.publish_stop_velocity=Mock()
        n.settle=Mock()
        n.get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:None))
        self.env.update(PoseStamped=lambda:NS(header=NS(),pose=NS(position=NS(),orientation=NS())),
                        NavigateToPose=NS(Goal=lambda **kwargs:NS(**kwargs)),
                        GoalStatus=NS(STATUS_SUCCEEDED=4,STATUS_CANCELED=5))
        finished=NS(done=Mock(return_value=True),result=Mock(return_value=NS(status=6,result=NS(error_code=208))))
        goal=NS(accepted=True,get_result_async=lambda:finished,cancel_goal_async=Mock(return_value='cancel'))
        n.navigator=NS(send_goal_async=lambda goal:'goal')
        n.result=Mock(return_value=goal)
        n.wait_for=lambda condition,*args:condition()
        return n,goal,finished

    def test_nav2_geometry_error_releases_action_before_retreat(self):
        n,goal,finished=self.navigation_stub()
        with self.assertRaises(self.blocked):
            n.navigate_once('transit',[1.,0.,0.])
        self.assertIsNone(n.goal)
        self.assertIsNone(n.goal_request)
        self.assertFalse(n.moving)
        n.set_enabled.assert_called_with(False)

    def test_loaded_near_goal_refines_samples_and_restores_on_success_and_interrupt(self):
        for interrupted, speed, distance, decel in ((False,0.,.0716,.6), (True,0.,.0716,.6),
                                                   (False,.6,.8,.3), (True,.6,.8,.3),
                                                   (False,.6,.53,.6), (True,.6,.53,.6)):
            n,goal,finished=self.navigation_stub()
            n.scene=NS(attached={'rack':'A'})
            n.pose=lambda:(1.2+distance,.1,0.)
            n.odom_velocity=(-speed,0.,0.)
            n.halt=Mock()
            values={'FollowPath.'+key: value for key,value in
                    [('min_vel_x',-.6),('max_vel_x',.6),('min_vel_y',-.6),('max_vel_y',.6),
                     ('decel_lim_x',-decel),('decel_lim_y',-decel)]}
            original=dict(values)
            def parameter(names,updates=None):
                if updates is not None:values.update(updates)
                return {name:values[name] for name in names}
            n.controller_doubles=parameter
            finished.done.return_value=False
            finished.result.return_value=NS(status=4,result=NS(error_code=0))
            def wait(condition,*args):
                if condition():return
                self.assertEqual(values,{'FollowPath.'+key: value for key,value in
                    [('min_vel_x',-.12),('max_vel_x',.12),('min_vel_y',-.12),('max_vel_y',.12),
                     ('decel_lim_x',-decel),('decel_lim_y',-decel)]})
                if speed:
                    # Even with 250 ms of command delay, configured slowing
                    # reaches 0.12 m/s outside the 6 cm goal region.
                    left=distance-.25*speed-(speed*speed-.12*.12)/(decel*2)
                    self.assertGreater(left,.06)
                if interrupted:raise KeyboardInterrupt()
                finished.done.return_value=True
                self.assertTrue(condition())
            n.wait_for=wait
            if interrupted:
                with self.assertRaises(KeyboardInterrupt):n.navigate_once('transit',[1.2,.1,0.])
                n.halt.assert_called_once()
            else:n.navigate_once('transit',[1.2,.1,0.])
            self.assertEqual(values,original)

    def test_recorded_empty_D_approach_brakes_early_and_restores_on_exit(self):
        fixture=json.loads((Path(__file__).parent/'data/d_boundary_20261126.json').read_text())
        for interrupted in (False,True):
            n,goal,finished=self.navigation_stub()
            n.scene=NS(attached=None);n.navigation_approach_distance=.8;n.halt=Mock()
            frame=[fixture['samples'][0]];n.pose=lambda:frame[0]['pose']
            values={'FollowPath.'+k:v for k,v in [('min_vel_x',-.7),('max_vel_x',.7),
                    ('min_vel_y',-.7),('max_vel_y',.7),('decel_lim_x',-.6),('decel_lim_y',-.6)]}
            original=dict(values)
            def parameter(names,updates=None):
                if updates is not None:values.update(updates)
                return {name:values[name] for name in names}
            n.controller_doubles=parameter;finished.done.return_value=False
            finished.result.return_value=NS(status=4,result=NS(error_code=0))
            first=[]
            def wait(condition,*args):
                if condition():return
                for sample in fixture['samples']:
                    frame[0]=sample;n.odom_velocity=(sample['speed'],0.,0.)
                    if condition():break
                    if values['FollowPath.max_vel_x']==.12:
                        first.append(sample)
                        if interrupted:raise KeyboardInterrupt()
                        finished.done.return_value=True
                        self.assertTrue(condition());break
                self.assertTrue(first,'Boundary window must engage on the real empty approach')
            n.wait_for=wait
            if interrupted:
                with self.assertRaises(KeyboardInterrupt):n.navigate_once('scan_approach',fixture['goal'])
                n.halt.assert_called_once()
            else:n.navigate_once('scan_approach',fixture['goal'])
            trigger=first[0];remaining=math.dist(trigger['pose'][:2],fixture['goal'][:2])
            self.assertGreater(remaining,.70)
            # Delay 0.4 s plus one 0.1 s control cycle, then a conservative
            # 0.25 m/s² decay to the fine limit: still >15 cm before the goal.
            travel=trigger['speed']*.5+max(0.,trigger['speed']**2-.12**2)/(.25*2)
            self.assertGreater(remaining-travel,.15)
            self.assertEqual(values,original)

    def test_boundary_braking_is_not_applied_to_other_empty_legs(self):
        n,goal,finished=self.navigation_stub()
        n.scene=NS(attached=None);n.navigation_approach_distance=.8
        n.pose=lambda:(0.,0.,0.);n.controller_doubles=Mock()
        finished.done.return_value=False;finished.result.return_value=NS(status=4,result=NS(error_code=0))
        def wait(condition,*args):
            if condition():return
            n.controller_doubles.assert_not_called();finished.done.return_value=True
            self.assertTrue(condition())
        n.wait_for=wait;n.navigate_once('transit',[.2,0.,0.])
        n.controller_doubles.assert_not_called()

    def test_stall_cancels_and_awaits_terminal_result(self):
        n,goal,finished=self.navigation_stub()
        self.env['time'].monotonic=Mock(side_effect=[0.,4.])
        finished.done.return_value=False
        finished.result.return_value=NS(status=5,result=NS(error_code=0))
        n.result=Mock(side_effect=[goal,NS(goals_canceling=[1]),None])
        with self.assertRaises(self.blocked):
            n.navigate_once('transit',[1.,0.,0.])
        self.assertIs(n.result.call_args_list[-1].args[0],finished)
        goal.cancel_goal_async.assert_called_once()
        self.assertIsNone(n.goal)

    def test_cancel_refusal_forbids_retreat(self):
        n,goal,finished=self.navigation_stub()
        self.env['time'].monotonic=Mock(side_effect=[0.,4.])
        finished.done.return_value=False
        n.result=Mock(side_effect=[goal,NS(goals_canceling=[])])
        with self.assertRaisesRegex(RuntimeError,'retreat forbidden'):
            n.navigate_once('transit',[1.,0.,0.])
        self.assertIs(n.goal,goal)


if __name__=='__main__':
    unittest.main()
