#!/usr/bin/env python3
"""Gazebo cargo mission with an explicitly simulated QR / close-range pose input."""
import argparse,json,math,os,time,subprocess,signal
from pathlib import Path
os.environ.setdefault('GZ_PARTITION','dase7503_field')
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from rclpy.signals import SignalHandlerOptions
from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.stringmsg_pb2 import StringMsg
from navigate import FieldNavigator,pose,TaskResult
from route_policy import transport_waypoints
from drive_policy import travel_limit
from nav2_msgs.msg import SpeedLimit
from photo_policy import CONFIG, visible, rack_options, choose
from scan_policy import START_MARKER,START_SCAN,SCAN_HOLD,approach_points,marker_visible,compare_approaches
from holonomic_follower import command as follow_command,remaining_distance,complete_goal_path
from drive_policy import CAPS
from alignment_policy import alignment_command
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid,Odometry
from action_msgs.msg import GoalStatus

RACKS={'D':(1.928,0.395),'B':(1.834,1.375),'A':(1.122,0.535),'C':(1.328,1.685)}
DROP={key:tuple(value) for key,value in CONFIG['drop_positions'].items()}

def angle(value):
    return math.atan2(math.sin(value),math.cos(value))

class Mission:
    def __init__(self):
        self.nav=FieldNavigator()
        self.nav.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        self.tf=Buffer()
        self.tf_listener=TransformListener(self.tf,self.nav)
        self.path_client=ActionClient(self.nav,ComputePathToPose,'compute_path_to_pose')
        self.global_grid=None
        self.nav.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda msg:setattr(self,'global_grid',msg),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.closing=False
        self.transport=GazeboNode()
        self.models={}
        self.attachments={}
        self.attachment_topics=[]
        self.odometry=None
        self.nav.create_subscription(Odometry,'odom',lambda msg:setattr(self,'odometry',msg),10)
        self.transport.subscribe(Pose_V,'/world/game_field/dynamic_pose/info',self.on_models)
        self.lift_pub=self.transport.advertise('/lift_height',Double)
        self.velocity=self.nav.create_publisher(Twist,'/cmd_vel_nav',10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cargo_pub=self.nav.create_publisher(String,'/mission/cargo',qos)
        self.status_pub=self.nav.create_publisher(String,'/mission/status',qos)
        self.mode_pub=self.nav.create_publisher(String,'/mission/drive_mode',qos)
        self.speed_pub=self.nav.create_publisher(SpeedLimit,'/speed_limit',10)
        self.mode='dock'
        self.mode_pub.publish(String(data=self.mode))
        self.nav.create_subscription(JointState,'/joint_states',self.on_joints,10)
        self.lift=None
        self.events=[]
        self.delivered=[]
        self.stop_requested=False
        self.nav.create_service(Trigger,'/mission/stop',self.request_stop)
        self.cargo=''
        self.result_path=Path(__file__).resolve().parent/'results'/('mission_'+time.strftime('%Y%m%d_%H%M%S')+'.json')
        self.result_path.parent.mkdir(exist_ok=True)
        self.pause(2)

    def request_stop(self,request,response):
        self.stop_requested=True
        response.success=True
        response.message='Stopping the current mission.'
        return response

    def check_stop(self):
        if self.stop_requested:
            raise RuntimeError('Mission stopped by operator')

    def on_models(self,msg):
        if self.closing:return
        for item in msg.pose:
            if item.name=='mycar' or item.name.startswith('rack_'):
                q=item.orientation
                self.models[item.name]=(item.id,item.position.x,item.position.y,item.position.z,
                    math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

    def on_joints(self,msg):
        if 'lift_joint' in msg.name:
            self.lift=msg.position[msg.name.index('lift_joint')]

    def pause(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(self.nav,timeout_sec=.05)

    def event(self,state,**details):
        entry={'state':state,'wall_time':time.time(),'simulation_seconds':self.nav.get_clock().now().nanoseconds/1e9,**details}
        self.events.append(entry)
        self.result_path.write_text(json.dumps(self.events,indent=2))
        text=json.dumps(entry)
        self.status_pub.publish(String(data=text))
        print(text,flush=True)

    def pause_sim(self,seconds):
        until=self.nav.get_clock().now().nanoseconds/1e9+seconds
        deadline=time.monotonic()+30
        while self.nav.get_clock().now().nanoseconds/1e9<until:
            self.check_stop()
            if time.monotonic()>deadline:raise RuntimeError('Simulation clock stopped during scan')
            self.pause(.03)

    def scan(self,value,marker,width,scan_point,yaw=math.pi,normal=0.,height=CONFIG['rack_marker_height']):
        self.stop()
        def current():
            _,x,y,_,heading=self.models['mycar'];return (x,y,heading)
        if not visible(current(),marker,width,normal,height):
            self.simulated_marker_align(*scan_point,yaw,tolerance=.012)
        if not visible(current(),marker,width,normal,height):
            raise RuntimeError('Card outside assumed 3D camera view or behind its face')
        details=dict(value=value,marker=marker,width=width,normal_yaw=normal,height=height)
        self.event('SCAN_BEGIN',**details,robot_pose=current())
        self.pause_sim(SCAN_HOLD)
        if not visible(current(),marker,width,normal,height):raise RuntimeError('Card lost during scan')
        self.event('SIMULATED_QR_DECODED',**details,robot_pose=current(),source='Assumed 3D geometry, no image decoder')

    def prestart(self):
        card=CONFIG['start'];marker=card['position'][:2]
        _,x,y,_,_=self.models['mycar'];yaw=math.atan2(marker[1]-y,marker[0]-x)
        heading=self.models['mycar'][4]
        self.event('PRESTART_BEGIN',marker=marker,implementation='final_car_urdf_vmware',initial_pose=[x,y,heading])
        if math.hypot(x-2.7,y-1.0)>.012 or abs(angle(heading-yaw))>.025:
            raise RuntimeError('Robot must start at the centre facing the QR marker')
        point=(2.7+.05*math.cos(yaw),1.0+.05*math.sin(yaw))
        self.event('START_FORWARD_APPROACH',target=point,target_yaw=yaw)
        self.simulated_marker_align(*point,yaw,tolerance=.008)
        self.scan('START',marker,card['width'],point,yaw,card['normal_yaw'],card['position'][2])
        # The next collision-planned empty journey restores travel heading.
        # Avoid a second separate turn while parked at START.

    def finish(self):
        self.event('DELIVERY_COMPLETE',racks=self.delivered)
        card=CONFIG['end'];x,y,yaw=card['scan_pose']
        self.event('NAVIGATE_TO_END')
        self.go(x,y,yaw)
        self.scan('END',card['position'][:2],card['width'],(x,y),yaw,card['normal_yaw'],card['position'][2])
        self.stop()

    def candidate_path(self,x,y):
        # Candidate comparison occurs while stopped. Every wait is bounded and
        # continues processing stop callbacks; the planner itself has no motion output.
        self.stop()
        goal=ComputePathToPose.Goal();goal.goal=pose(self.nav,2.7-x,1-y,0.)
        goal.planner_id='GridBased';goal.use_start=False
        request=self.path_client.send_goal_async(goal);deadline=time.monotonic()+3.
        while not request.done():
            self.pause(.035);self.check_stop();self.velocity.publish(Twist())
            if time.monotonic()>deadline:return None
        handle=request.result()
        if not handle.accepted:return None
        result=handle.get_result_async()
        while not result.done():
            self.pause(.035);self.check_stop();self.velocity.publish(Twist())
            if time.monotonic()>deadline:handle.cancel_goal_async();return None
        self.check_stop();response=result.result()
        if response.status!=GoalStatus.STATUS_SUCCEEDED:return None
        return [(p.pose.position.x,p.pose.position.y) for p in response.result.path.poses]

    def stop(self):
        # Observe a stable zero velocity instead of sleeping at every transition.
        deadline=time.monotonic()+5.;stable_since=None
        while time.monotonic()<deadline:
            self.velocity.publish(Twist());self.pause(.025)
            now=self.nav.get_clock().now().nanoseconds/1e9
            msg=self.odometry
            if msg is None:continue
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            v=msg.twist.twist
            stopped=(0<=now-stamp<.2 and math.hypot(v.linear.x,v.linear.y)<.008 and abs(v.angular.z)<.02)
            if stopped:
                if stable_since is None:stable_since=now
                if now-stable_since>=.10:return
            else:stable_since=None
        raise RuntimeError('Fresh odometry did not confirm a stopped vehicle')

    def go(self,x,y,yaw=math.pi):
        self.set_drive_mode('loaded' if self.cargo else 'empty')
        gx,gy,heading=2.7-x,1-y,angle(yaw-math.pi)
        points=[];next_plan=0.;best_remaining=float('inf');last_progress=None
        request_future=None;result_future=None;plan_handle=None;request_wall=0.
        deadline=time.monotonic()+180
        while time.monotonic()<deadline:
            self.check_stop()
            self.pause(.035)
            self.check_stop()
            now=self.nav.get_clock().now().nanoseconds/1e9
            # Planning is asynchronous: stop requests and fresh localization
            # remain checked on every control cycle, including slow planning.
            if (request_future is not None or result_future is not None) and time.monotonic()-request_wall>3.:
                if plan_handle is not None:plan_handle.cancel_goal_async()
                self.stop();raise RuntimeError('Path planner reply timed out')
            if request_future is not None and request_future.done():
                plan_handle=request_future.result();request_future=None
                if not plan_handle.accepted:raise RuntimeError('Path request rejected')
                result_future=plan_handle.get_result_async()
            if result_future is not None and result_future.done():
                response=result_future.result();result_future=None;plan_handle=None
                if response.status!=GoalStatus.STATUS_SUCCEEDED or len(response.result.path.poses)<2:
                    raise RuntimeError('Nav2 could not produce a collision-planned path')
                points=[(p.pose.position.x,p.pose.position.y) for p in response.result.path.poses]
                self.event('PATH_PLANNED',world_goal=[x,y,yaw],points=len(points),path_length_m=sum(math.dist(a,b) for a,b in zip(points,points[1:])),endpoint_map=points[-1],goal_gap_m=math.dist(points[-1],(gx,gy)))
            try:
                tf=self.tf.lookup_transform('map','base_footprint',rclpy.time.Time())
            except TransformException:
                self.velocity.publish(Twist());continue
            age=now-(tf.header.stamp.sec+tf.header.stamp.nanosec/1e9)
            if age>.35:
                self.velocity.publish(Twist());continue
            p,q=tf.transform.translation,tf.transform.rotation
            robot=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            if math.hypot(gx-p.x,gy-p.y)<.045 and abs(angle(heading-robot[2]))<.035:
                self.stop();self.event('ARRIVED',world_goal=[x,y,yaw]);return
            if now>=next_plan and request_future is None and result_future is None:
                if not self.path_client.server_is_ready():
                    self.velocity.publish(Twist());continue
                goal=ComputePathToPose.Goal();goal.start=pose(self.nav,*robot);goal.goal=pose(self.nav,gx,gy,heading)
                goal.use_start=True;goal.planner_id='GridBased'
                request_future=self.path_client.send_goal_async(goal);request_wall=time.monotonic()
                next_plan=now+2.
            points=complete_goal_path(points,(gx,gy),self.path_segment_free)
            if points:
                progress=remaining_distance(points,robot)+.1*abs(angle(heading-robot[2]))
                if progress<best_remaining-.02:best_remaining=progress;last_progress=now
                if last_progress is not None and now-last_progress>8:raise RuntimeError('No improvement along path for 8 simulation seconds')
            vx,vy,w=follow_command(points,robot,heading,CAPS[self.mode],self.path_segment_free)
            msg=Twist();msg.linear.x=vx;msg.linear.y=vy;msg.angular.z=w
            self.velocity.publish(msg)
        self.stop();raise RuntimeError('Navigation timed out')

    def path_segment_free(self,a,b):
        grid=self.global_grid
        if grid is None:return False
        now=self.nav.get_clock().now().nanoseconds/1e9
        if now-(grid.header.stamp.sec+grid.header.stamp.nanosec/1e9)>1.:return False
        info=grid.info;q=info.origin.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        steps=max(1,math.ceil(math.dist(a,b)/(info.resolution*.4)))
        for i in range(steps+1):
            x=a[0]+(b[0]-a[0])*i/steps-info.origin.position.x
            y=a[1]+(b[1]-a[1])*i/steps-info.origin.position.y
            col=math.floor((math.cos(yaw)*x+math.sin(yaw)*y)/info.resolution)
            row=math.floor((-math.sin(yaw)*x+math.cos(yaw)*y)/info.resolution)
            if not (0<=col<info.width and 0<=row<info.height):return False
            value=grid.data[row*info.width+col]
            if value<0 or value>=99:return False
        return True

    def set_drive_mode(self,mode):
        self.mode=mode
        self.mode_pub.publish(String(data=mode))
        self.event('DRIVE_MODE',mode=mode)

    def set_speed_limit(self,speed):
        msg=SpeedLimit()
        msg.header.stamp=self.nav.get_clock().now().to_msg()
        # Percentage always recalculates from the configured cruise limits in Jazzy DWB.
        msg.percentage=True
        msg.speed_limit=100.*speed/.30
        self.speed_pub.publish(msg)

    def simulated_marker_align(self,x,y,yaw=math.pi,tolerance=.006):
        # Gazebo pose substitutes for the future camera-to-QR relative pose.
        # This local alignment adapter is simulation-only.
        self.set_drive_mode('dock')
        deadline=time.monotonic()+180
        while time.monotonic()<deadline:
            self.check_stop()
            self.pause(.05)
            _,rx,ry,_,heading=self.models['mycar']
            dx,dy=x-rx,y-ry
            error=angle(yaw-heading)
            if math.hypot(dx,dy)<tolerance and abs(error)<.025:
                self.stop()
                # Braking can move the car beyond the sample that initiated it.
                # Verify the final pose before declaring precision docking complete.
                _,rx,ry,_,heading=self.models['mycar']
                error=angle(yaw-heading);distance=math.hypot(x-rx,y-ry)
                if distance<tolerance and abs(error)<.025:
                    self.event('SIMULATED_MARKER_ALIGNMENT',error_m=distance,error_rad=error)
                    return
                continue
            msg=Twist()
            msg.linear.x,msg.linear.y,msg.angular.z=alignment_command(
                math.cos(heading)*dx+math.sin(heading)*dy,
                -math.sin(heading)*dx+math.cos(heading)*dy,error,CAPS['dock'])
            self.velocity.publish(msg)
        self.stop()
        raise RuntimeError('Close-range alignment timed out')

    def attach(self,letter):
        topic='/rack_'+letter+'/attachment_state'
        self.attachments.pop(letter,None)
        def state(msg):
            if not self.closing:self.attachments[letter]=msg.data
        self.transport.subscribe(StringMsg,topic,state)
        self.attachment_topics.append(topic)
        request=EntityPlugin_V()
        request.entity.id=self.models['mycar'][0]
        request.entity.type=2
        plugin=request.plugins.add()
        plugin.name='gz::sim::systems::DetachableJoint'
        plugin.filename='gz-sim-detachable-joint-system'
        plugin.innerxml=(
            '<parent_link>lift_platform</parent_link>'
            '<child_model>rack_'+letter+'</child_model><child_link>body</child_link>'
            '<detach_topic>/rack_'+letter+'/detach</detach_topic>'
            '<attach_topic>/rack_'+letter+'/attach</attach_topic>'
            '<output_topic>/rack_'+letter+'/attachment_state</output_topic>')
        from google.protobuf.text_format import MessageToString
        result=subprocess.run(
            ['gz','service','-s','/world/game_field/entity/system/add',
             '--reqtype','gz.msgs.EntityPlugin_V','--reptype','gz.msgs.Boolean',
             '--timeout','10000','--req',MessageToString(request)],
            capture_output=True,text=True,timeout=15)
        if 'data: true' not in result.stdout:
            raise RuntimeError('Attachment request was not confirmed. Stop before retrying: '+result.stdout+result.stderr)
        # Gazebo 8 publishes attachment state only on transitions. Its first
        # sample may precede transport discovery. Recover while still grounded
        # with an explicit detach/attach handshake, never by assuming success.
        deadline=time.monotonic()+5.;initial_wait=time.monotonic()+.35
        while self.attachments.get(letter)!='attached' and time.monotonic()<initial_wait:
            self.check_stop();self.pause(.025)
        if self.attachments.get(letter)!='attached':
            detach=self.transport.advertise('/rack_'+letter+'/detach',Empty)
            reattach=self.transport.advertise('/rack_'+letter+'/attach',Empty)
            while self.attachments.get(letter)!='detached':
                self.check_stop();detach.publish(Empty());self.pause(.04)
                if time.monotonic()>deadline:raise RuntimeError('No detached-state confirmation during attachment recovery')
            while self.attachments.get(letter)!='attached':
                self.check_stop();reattach.publish(Empty());self.pause(.04)
                if time.monotonic()>deadline:raise RuntimeError('No attached-state confirmation during attachment recovery')

    def set_lift(self,height):
        self.lift_pub.publish(Double(data=height))
        deadline=time.monotonic()+30;stable_since=None
        while time.monotonic()<deadline:
            self.check_stop();self.pause(.025)
            now=self.nav.get_clock().now().nanoseconds/1e9
            if self.lift is not None and abs(self.lift-height)<.003:
                if stable_since is None:stable_since=now
                if now-stable_since>=.15:return
            else:stable_since=None
        raise RuntimeError('Lift failed to reach target height')

    def deliver(self,letter):
        x,y=RACKS[letter]
        heading=math.pi
        self.event('NAVIGATE_TO_RACK',rack=letter)
        options=rack_options(x,y)
        paths={side:self.candidate_path(*o['point']) for side,o in options.items()}
        selected,costs=choose(paths,options,self.models['mycar'][4])
        option=options[selected];heading=option['yaw']
        self.event('APPROACH_CHOICE',rack=letter,selected=selected,
                   estimated_seconds={k:v if math.isfinite(v) else None for k,v in costs.items()})
        self.go(*option['point'],heading)
        self.scan('RACK'+letter+'_SIMULATION',option['marker'],CONFIG['rack_marker_width'],
                  option['point'],heading,option['normal'],CONFIG['rack_marker_height'])
        self.event('DOCK_BEGIN',rack=letter,direction='forward',sensor='Gazebo true pose; camera adapter pending')
        self.simulated_marker_align(x,y,heading)
        self.event('DOCK_END',rack=letter)
        _,cx,cy,_,cyaw=self.models['mycar']
        _,rx,ry,_,ryaw=self.models['rack_'+letter]
        relative=(math.cos(cyaw)*(rx-cx)+math.sin(cyaw)*(ry-cy),
                  -math.sin(cyaw)*(rx-cx)+math.cos(cyaw)*(ry-cy),angle(ryaw-cyaw))
        self.event('CARGO_ALIGNMENT',rack=letter,relative_pose=relative,
                   source='Gazebo measured docking pose; camera adapter pending')
        self.cargo=letter
        self.cargo_pub.publish(String(data=letter))
        self.set_lift(.090)
        self.event('LIFTED',rack=letter,rack_pose=self.models['rack_'+letter],lift=self.lift)
        if self.models['rack_'+letter][3]<.025:
            raise RuntimeError('Rack did not clear floor')
        self.transport_cargo(letter,heading)

    def transport_cargo(self,letter,heading=math.pi):
        self.cargo=letter
        self.cargo_pub.publish(String(data=letter))
        self.event('TRANSPORT_BEGIN',rack=letter,strategy=os.environ.get('MISSION_ROUTE','optimized'))
        rx=self.models['mycar'][1]
        for x,y in transport_waypoints(letter,rx,DROP[letter],os.environ.get('MISSION_ROUTE','optimized')):
            self.go(x,y,heading)
        self.simulated_marker_align(*DROP[letter],heading)
        self.event('LOWERING',rack=letter)
        self.set_lift(0.0)
        deadline=time.monotonic()+5
        settled_since=None
        while time.monotonic()<deadline:
            self.check_stop()
            self.pause(.04)
            now=self.nav.get_clock().now().nanoseconds/1e9
            if abs(self.models['rack_'+letter][3])<.002:
                if settled_since is None:
                    settled_since=now
                if now-settled_since>=.15:
                    break
            else:
                settled_since=None
        else:
            raise RuntimeError('Rack floor settling not confirmed')
        self.cargo=''
        self.cargo_pub.publish(String(data=''))
        rack_pose=self.models['rack_'+letter]
        if not (.10 < rack_pose[1] < .70 and .50 < rack_pose[2] < 1.50 and abs(rack_pose[3]) < .005):
            raise RuntimeError('Rack placement has not been confirmed in the green region')
        self.delivered.append(letter)
        self.event('DROPPED',rack=letter,rack_pose=rack_pose)
        self.simulated_marker_align(DROP[letter][0]+.28,DROP[letter][1],heading,tolerance=.015)
        self.event('DELIVERED',rack=letter)

    def close(self):
        # Disconnect native Gazebo callbacks while Python is still alive.
        # Leaving the subscription until interpreter teardown can segfault.
        self.closing=True
        self.transport.unsubscribe('/world/game_field/dynamic_pose/info')
        for topic in self.attachment_topics:self.transport.unsubscribe(topic)
        self.lift_pub=None
        self.transport=None
        self.nav.destroy_node()

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--simulate-qr',action='store_true',required=True,help='Explicitly enable simulated QR and camera alignment input.')
    parser.add_argument('--racks',default='A,B,C,D',help='Requested rack subset; carry order is always A, B, C, D.')
    parser.add_argument('--resume-cargo',choices=list(RACKS))
    args=parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    mission=Mission()
    def request_stop(signum,frame):
        mission.stop_requested=True
    signal.signal(signal.SIGINT,request_stop)
    signal.signal(signal.SIGTERM,request_stop)
    try:
        mission.nav.waitUntilNav2Active()
        mission.prestart()
        if args.resume_cargo:
            mission.transport_cargo(args.resume_cargo, math.pi)
        for letter in sorted(filter(None,args.racks.split(','))):
            mission.deliver(letter)
        mission.finish()
        mission.event('MISSION_COMPLETE',racks=mission.delivered)
    except BaseException as error:
        mission.nav.cancelTask()
        mission.stop()
        mission.event('MISSION_STOPPED',error=str(error),cargo=mission.cargo)
        raise
    finally:
        mission.close()
        rclpy.shutdown()
if __name__=='__main__':main()
