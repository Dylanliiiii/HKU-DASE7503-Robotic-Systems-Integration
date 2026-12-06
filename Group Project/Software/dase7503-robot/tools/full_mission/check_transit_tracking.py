#!/usr/bin/env python3
"""Check via-point tracking with native DWB/BT and a synthetic odometry plant.

Uses a free synthetic map and a straight-segment fixture planner. B/C empty
aisle routes use via points; optional D reverse delivery keeps two stopped goals.
This does not establish field clearance or mission duration.
No chassis nodes, serial devices, camera, lift, or physical topics are opened.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '93' or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise RuntimeError('Use rehearsal domain 93 with LOCALHOST discovery.')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--reverse-delivery',action='store_true',
                        help='Check D as two stopped loaded goals, at heading pi with body-frame reverse motion.')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    import rclpy
    from rclpy.action import ActionClient,ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import PoseStamped,TransformStamped,Twist
    from nav_msgs.msg import OccupancyGrid,Odometry,Path as NavPath
    from nav2_msgs.action import NavigateThroughPoses,ComputePathThroughPoses
    from rcl_interfaces.srv import SetParameters
    from rcl_interfaces.msg import Parameter,ParameterValue,ParameterType
    from lifecycle_msgs.srv import ChangeState
    from tf2_ros import TransformBroadcaster
    import yaml

    def until(predicate,seconds=5.):
        deadline=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>=deadline:raise TimeoutError('Native tracking fixture timed out')
            time.sleep(.01)

    def result(future,seconds=5.):
        until(future.done,seconds);return future.result()

    ns='/timing_transit_check'
    class Plant(Node):
        def __init__(self):
            super().__init__('plant',namespace=ns)
            self.xy=[1.578,.465];self.heading=0.;self.velocity=[0.,0.];self.ramp=[0.,0.]
            self.command=[0.,0.];self.enabled=False;self.last=time.monotonic();self.history=[]
            self.tf=TransformBroadcaster(self)
            self.odom=self.create_publisher(Odometry,ns+'/odom',10)
            self.create_subscription(Twist,ns+'/cmd_vel',self.on_command,10)
            self.map=self.create_publisher(OccupancyGrid,ns+'/map',
                QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            group=ReentrantCallbackGroup()
            self.planner=ActionServer(self,ComputePathThroughPoses,'compute_path_through_poses',
                                     self.plan,callback_group=group)
            self.create_timer(.02,self.tick,callback_group=group)
            self.create_timer(.5,self.publish_map,callback_group=group)

        def on_command(self,msg):
            self.command=[msg.linear.x,msg.linear.y]
            assert abs(msg.angular.z)<1e-8,'Heading hold produced an angular command'

        def pose(self,x,y):
            p=PoseStamped();p.header.frame_id='map';p.header.stamp=self.get_clock().now().to_msg()
            p.pose.position.x=float(x);p.pose.position.y=float(y)
            p.pose.orientation.z=math.sin(self.heading/2);p.pose.orientation.w=math.cos(self.heading/2)
            return p

        def tick(self):
            now=time.monotonic();dt=min(.05,now-self.last);self.last=now
            for i in range(2):
                target=self.command[i] if self.enabled else 0.
                self.ramp[i]+=max(-.6*dt,min(.6*dt,target-self.ramp[i]))
                self.velocity[i]+=(self.ramp[i]-self.velocity[i])*min(1.,dt/.10)
            if self.enabled:
                c,s=math.cos(self.heading),math.sin(self.heading)
                self.xy[0]+=(c*self.velocity[0]-s*self.velocity[1])*dt
                self.xy[1]+=(s*self.velocity[0]+c*self.velocity[1])*dt
            p=self.pose(*self.xy)
            tf=TransformStamped();tf.header=p.header;tf.child_frame_id='base_link'
            tf.transform.translation.x,tf.transform.translation.y=self.xy
            tf.transform.rotation=p.pose.orientation;self.tf.sendTransform(tf)
            odom=Odometry();odom.header=p.header;odom.child_frame_id='base_link';odom.pose.pose=p.pose
            odom.twist.twist.linear.x,odom.twist.twist.linear.y=self.velocity;self.odom.publish(odom)
            if self.enabled:self.history.append([now,*self.xy,*self.velocity,*self.command])

        def publish_map(self):
            grid=OccupancyGrid();grid.header=self.pose(0.,0.).header
            grid.info.width=220;grid.info.height=160;grid.info.resolution=.02
            grid.info.origin.position.x=-1.;grid.info.origin.position.y=-1.2
            grid.info.origin.orientation.w=1.;grid.data=[0]*(220*160);self.map.publish(grid)

        def plan(self,handle):
            path=NavPath();path.header=self.pose(*self.xy).header;start=list(self.xy)
            for goal in handle.request.goals:
                end=[goal.pose.position.x,goal.pose.position.y]
                count=max(2,math.ceil(math.dist(start,end)/.015))
                for i in range(count+1):
                    path.poses.append(self.pose(*(a+(b-a)*i/count for a,b in zip(start,end))))
                start=end
            handle.succeed();return ComputePathThroughPoses.Result(path=path)

    source=Path(__file__).resolve().parents[2]
    plan=json.loads((source/'tools/full_mission/plan.json').read_text())
    settings=yaml.safe_load((source/'navigation/dase7503_nav/config/nav2_params.yaml').read_text())
    controller=copy.deepcopy(settings['controller_server']['ros__parameters'])
    controller['odom_topic']=ns+'/odom';controller['goal_checker']['yaw_goal_tolerance']=math.pi
    controller['FollowPath'].update(min_vel_x=-.7,max_vel_x=.7,min_vel_y=-.7,max_vel_y=.7,
        max_speed_xy=.7,max_vel_theta=0.,min_speed_theta=0.,sim_time=1.,
        acc_lim_x=.6,acc_lim_y=.6,decel_lim_x=-.6,decel_lim_y=-.6)
    costmap=copy.deepcopy(settings['local_costmap']['local_costmap']['ros__parameters'])
    costmap.update(global_frame='map',plugins=['static_layer','inflation_layer'])
    costmap['static_layer']={'plugin':'nav2_costmap_2d::StaticLayer',
                            'map_topic':ns+'/map','map_subscribe_transient_local':True}
    costmap['inflation_layer'].update(inflation_radius=.35,cost_scaling_factor=5.)
    if args.reverse_delivery:
        from decision.cargo_scene import CargoScene,compose,planner_footprint,reorient_loaded_base
        scene=CargoScene(plan['scene']);d=plan['racks'][-1]
        pickup=compose(d['pickup'],[-.01,0.,0.]);scene.pickup('D',pickup)
        costmap['footprint']=json.dumps(planner_footprint(scene.snapshot()['footprint']))
        drop_approach=reorient_loaded_base(d['drop_approach'],math.pi,scene.attached['relative_pose'])
    bt=copy.deepcopy(settings['bt_navigator']['ros__parameters'])
    bt.update(odom_topic=ns+'/odom',navigators=['navigate_through_poses'],bond_heartbeat_period=0.,
        default_nav_through_poses_bt_xml=str(source/'navigation/dase7503_nav/config/full_mission_through_no_recovery.xml'))
    params=args.output/'params.yaml'
    params.write_text(yaml.safe_dump({'/**':{'ros__parameters':{'enable_stamped_cmd_vel':False}},
        ns+'/controller_server':{'ros__parameters':controller},
        ns+'/local_costmap/local_costmap':{'ros__parameters':costmap},
        ns+'/bt_navigator':{'ros__parameters':bt}}))
    rclpy.init();plant=Plant();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(plant)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    processes=[];logs=[];results=[]
    try:
        for package,exe in [('nav2_controller','controller_server'),('nav2_bt_navigator','bt_navigator')]:
            log=(args.output/(exe+'.log')).open('w');logs.append(log)
            processes.append(subprocess.Popen([
                str(Path(get_package_prefix(package))/'lib'/package/exe),
                '--ros-args','-r','__ns:='+ns,'--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT))
            client=plant.create_client(ChangeState,exe+'/change_state')
            assert client.wait_for_service(timeout_sec=8.)
            for state in (1,3):
                request=ChangeState.Request();request.transition.id=state
                assert result(client.call_async(request),8.).success
        nav=ActionClient(plant,NavigateThroughPoses,'navigate_through_poses')
        assert nav.wait_for_server(timeout_sec=3.)
        cases=[(r['rack']+'_empty',plan['racks'][i-1]['exit_clear'],r['scan_approach'])
               for i,r in enumerate(plan['racks']) if r['rack'] in ('B','C')]
        if args.reverse_delivery:
            center=[*plan['transit_center'][:2],math.pi]
            cases=[('D_leave_pickup',pickup,center),('D_reverse_to_slot',center,drop_approach)]
        parameters=plant.create_client(SetParameters,'controller_server/set_parameters')
        assert parameters.wait_for_service(timeout_sec=3.)
        def set_xy_limit(value):
            values={'FollowPath.min_vel_x':-value,'FollowPath.max_vel_x':value,
                    'FollowPath.min_vel_y':-value,'FollowPath.max_vel_y':value}
            reply=result(parameters.call_async(SetParameters.Request(parameters=[
                Parameter(name=k,value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=v))
                for k,v in values.items()])))
            assert len(reply.results)==4 and all(r.successful for r in reply.results)
        for name,start,final in cases:
            plant.enabled=False;plant.xy=list(start[:2]);plant.heading=start[2];plant.command=[0.,0.]
            plant.velocity=[0.,0.];plant.ramp=[0.,0.];plant.history=[]
            if args.reverse_delivery:set_xy_limit(.7)
            time.sleep(.25);feedback=[]
            goals=([plant.pose(*final[:2])] if args.reverse_delivery else
                   [plant.pose(*plan['transit_center'][:2]),plant.pose(*final[:2])])
            handle=result(nav.send_goal_async(NavigateThroughPoses.Goal(
                poses=goals),
                feedback_callback=lambda msg:feedback.append(msg.feedback.number_of_poses_remaining)))
            assert handle.accepted;terminal=handle.get_result_async();plant.enabled=True
            began=time.monotonic();fine=False
            while not terminal.done() and time.monotonic()-began < 25.:
                if args.reverse_delivery and not fine:
                    speed=math.hypot(*plant.velocity)
                    distance=max(.25,.12+.25*speed+max(0.,speed*speed-.12*.12)/(2*.6))
                    if math.dist(plant.xy,final[:2])<=distance:
                        set_xy_limit(.12);fine=True
                time.sleep(.02)
            if not terminal.done():
                result(handle.cancel_goal_async());result(terminal)
                raise TimeoutError('Did not complete '+name)
            plant.enabled=False;reply=terminal.result()
            minimum=min(math.dist(row[1:3],plan['transit_center'][:2]) for row in plant.history)
            record=dict(case=name,status=reply.status,error_code=reply.result.error_code,
                min_via_distance_m=minimum,final_error_m=math.dist(plant.xy,final[:2]),
                via_feedback_seen=1 in feedback,elapsed_s=time.monotonic()-began)
            if args.reverse_delivery:
                record.update(heading=plant.heading,fine_approach_entered=fine,
                              min_body_vx_command=min(row[5] for row in plant.history))
            results.append(record)
            (args.output/(name+'.json')).write_text(json.dumps(dict(result=record,trace=plant.history),indent=2)+'\n')
            print(json.dumps(record),flush=True)
            assert reply.status==4 and reply.result.error_code==0,record
            assert record['final_error_m']<=.07,record
            if args.reverse_delivery:
                assert record['min_body_vx_command']<-.02 and fine,record
            else:assert minimum<=.06 and 1 in feedback,record
        report=dict(status='passed',cases=results,hardware_opened=False,native_controller='DWB',
            native_bt=True,map='synthetic free map',planner='straight-segment fixture',
            reverse_delivery=args.reverse_delivery,
            limitation='Checks controller direction/goal tracking, not field clearance or mission time.')
        (args.output/'result.json').write_text(json.dumps(report,indent=2)+'\n')
    finally:
        plant.enabled=False
        for process in reversed(processes):
            process.terminate()
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=2)
        for log in logs:log.close()
        executor.shutdown(timeout_sec=3);thread.join(timeout=3);plant.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
