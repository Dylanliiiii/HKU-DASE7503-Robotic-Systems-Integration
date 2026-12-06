#!/usr/bin/env python3
"""Simulation navigation. Map origin is the initial blue-zone robot pose."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
from std_srvs.srv import Empty
from lifecycle_msgs.srv import GetState
from rclpy.signals import SignalHandlerOptions


class FieldNavigator(BasicNavigator):
    def _waitForNodeToActivate(self, node_name):
        # Service replies can be lost while a VM is busy starting Gazebo.
        # Retry with a bounded wait instead of blocking forever on one future.
        client = self.create_client(GetState, node_name + '/get_state')
        deadline = time.monotonic() + 90
        try:
            while time.monotonic() < deadline:
                if not client.wait_for_service(timeout_sec=1.0):
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
                if future.done() and future.exception() is None:
                    if future.result().current_state.label == 'active':
                        return
                else:
                    future.cancel()
                rclpy.spin_once(self, timeout_sec=.2)
            raise RuntimeError('Navigation node did not become active: ' + node_name)
        finally:
            self.destroy_client(client)

    def _setInitialPose(self):
        msg=PoseWithCovarianceStamped()
        msg.header.frame_id="map"
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.pose=self.initial_pose.pose
        msg.pose.covariance[0]=.15**2
        msg.pose.covariance[7]=.15**2
        msg.pose.covariance[35]=.20**2
        self.initial_pose_pub.publish(msg)

    def _waitForInitialPose(self):
        deadline=time.monotonic()+45
        last_sent=0
        while not self.initial_pose_received:
            if time.monotonic()>deadline:
                raise RuntimeError("No localization received within 45 seconds")
            if time.monotonic()-last_sent>2:
                self._setInitialPose()
                last_sent=time.monotonic()
            rclpy.spin_once(self,timeout_sec=.1)

def pose(nav,x,y,yaw):
    msg=PoseStamped()
    msg.header.frame_id='map'
    msg.header.stamp=nav.get_clock().now().to_msg()
    msg.pose.position.x=float(x)
    msg.pose.position.y=float(y)
    msg.pose.orientation.z=math.sin(yaw/2)
    msg.pose.orientation.w=math.cos(yaw/2)
    return msg

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--initialize',action='store_true',help='Use only when robot is in blue start region, facing inward.')
    parser.add_argument('--goals',default='destination,blue')
    parser.add_argument('--timeout',type=float,default=150)
    args=parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nav=FieldNavigator()
    nav.set_parameters([rclpy.parameter.Parameter("use_sim_time",value=True)])
    for _ in range(10):
        rclpy.spin_once(nav,timeout_sec=.1)
    estimates=[]
    nav.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',estimates.append,10)
    if args.initialize:
        nav.setInitialPose(pose(nav,0,0,0.956133374873))
    nav.waitUntilNav2Active()
    if args.initialize:
        client=nav.create_client(Empty,'/request_nomotion_update')
        if client.wait_for_service(timeout_sec=8):
            for _ in range(10):
                f=client.call_async(Empty.Request())
                rclpy.spin_until_future_complete(nav,f,timeout_sec=2)
                end=time.monotonic()+.5
                while time.monotonic()<end:
                    rclpy.spin_once(nav,timeout_sec=.1)
        if estimates:
            m=estimates[-1]
            print('INITIAL_LOCALIZATION',m.pose.pose,flush=True)
    goals={
      'destination':(2.30,0.0,0.0),
      'blue':(0.0,0.0,0.0),
      'rack_A':(1.88,0.465,0.0),
      'rack_B':(.55,-0.375,0.0),
      'rack_C':(1.75,-0.685,0.0),
      'rack_D':(.45,0.605,0.0)}
    results=[]
    try:
        for name in filter(None,args.goals.split(',')):
            target=goals[name]
            print('GOAL',name,target,flush=True)
            nav.goToPose(pose(nav,*target))
            started=time.monotonic()
            while not nav.isTaskComplete():
                if time.monotonic()-started>args.timeout:
                    nav.cancelTask()
                    raise RuntimeError('Navigation timed out at '+name)
                time.sleep(.1)
            result=nav.getResult()
            record={'goal':name,'success':result==TaskResult.SUCCEEDED,'wall_seconds':round(time.monotonic()-started,1)}
            results.append(record)
            print('RESULT',json.dumps(record),flush=True)
            if result!=TaskResult.SUCCEEDED:
                raise RuntimeError('Navigation failed at '+name)
    except (KeyboardInterrupt,Exception):
        nav.cancelTask()
        raise
    finally:
        if results:
            root=Path(__file__).resolve().parent/'results'
            root.mkdir(exist_ok=True)
            (root/('run_'+time.strftime('%Y%m%d_%H%M%S')+'.json')).write_text(json.dumps(results,indent=2))
        nav.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':
    main()
