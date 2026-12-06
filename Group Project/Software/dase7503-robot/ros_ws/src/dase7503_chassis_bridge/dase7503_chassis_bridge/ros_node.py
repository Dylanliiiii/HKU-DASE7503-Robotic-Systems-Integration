"""ROS velocity/diagnostics adapter; v5 adds lift execution feedback, without position sensors or odometry."""
import json
import math
import time
from dataclasses import asdict
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile,HistoryPolicy,ReliabilityPolicy,qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist,TwistStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from .control import Controller
from .protocol import IDENTITY
from .serial_transport import SerialTransport,find_port


class ChassisBridge(Node):
    def __init__(self):
        super().__init__('chassis_bridge')
        defaults={'port':'auto','cmd_vel_topic':'/navigation/cmd_vel_candidate',
                  'enable_motion':False,'operator_control':False,'command_timeout':.22,'feedback_timeout':.6,
                  'reconnect_interval':1.0,'firmware_version':2,'status_period':.5}
        for k,v in defaults.items():
            self.declare_parameter(k,v,ParameterDescriptor(read_only=True))
        self.settings={k:self.get_parameter(k).value for k in defaults}
        if self.get_parameter('use_sim_time').value:
            raise ValueError('Physical serial bridge requires use_sim_time=false')
        reconnect=self.settings['reconnect_interval']
        if not math.isfinite(reconnect) or reconnect<.5:
            raise ValueError('reconnect_interval must be finite and >= 0.5 s')
        self.controller=Controller(self.settings['command_timeout'],self.settings['feedback_timeout'],
                                   self.settings['enable_motion'],self.settings['firmware_version'],
                                   self.settings['status_period'],operator_control=self.settings['operator_control'])
        self.transport=None;self.port='';self.next_connect=0.;self.last_warning=-100.
        # High-rate v4 wheel telemetry must not block UART watchdogs on slow observers.
        state_qos=qos_profile_sensor_data if self.settings['firmware_version'] in (4,5) else 10
        self.state_pub=self.create_publisher(String,'/chassis/state',state_qos)
        self.lift_pub=None
        if self.controller.lift:
            self.lift_pub=self.create_publisher(String,'/lift/state',10)
            for name,operation in (('initialize_low','INIT'),('up','UP'),('down','DOWN'),('reset_fault','RESET')):
                self.create_service(Trigger,'/lift/'+name,
                                    lambda request,response,op=operation:self.on_lift(op,response))
            self.create_service(Trigger,'/lift/stop',self.on_lift_stop)
        self.status_pub=self.create_publisher(DiagnosticArray,'/chassis/status',10)
        self.sent_pub=self.create_publisher(TwistStamped,'/chassis/command_sent',10)
        qos=QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Twist,self.settings['cmd_vel_topic'],self.on_command,qos)
        self.create_service(SetBool,'/chassis/set_enabled',self.on_enabled)
        self.create_service(Trigger,'/chassis/reset_fault',self.on_reset)
        self.create_service(Trigger,'/chassis/stop',self.on_stop)
        self.create_timer(min(.05,self.settings['status_period']),self.step)
        self.create_timer(.2,self.publish_status)
        self.get_logger().info(self.controller.identity + '; motion initially disabled unless explicitly configured')

    def on_command(self,msg):
        other=(msg.linear.z,msg.angular.x,msg.angular.y)
        if not all(math.isfinite(v) and abs(v)<1e-12 for v in other):
            self.controller.reject('unsupported_velocity_axes')
        else:
            before=self.controller.rejected_commands
            self.controller.command(msg.linear.x,msg.linear.y,msg.angular.z,time.monotonic())
            if self.controller.rejected_commands!=before:
                self.get_logger().warning('Velocity rejected: '+self.controller.reason,throttle_duration_sec=2.)
        self.flush()

    def on_enabled(self,request,response):
        response.success,response.message=self.controller.set_enabled(request.data,time.monotonic())
        self.flush();return response

    def on_reset(self,request,response):
        response.success,response.message=self.controller.reset_fault(time.monotonic())
        self.flush();return response

    def on_stop(self,request,response):
        self.controller.set_enabled(False,time.monotonic());self.flush()
        response.success=True;response.message='motion disabled; STOP requested, check wheel feedback for physical rest'
        return response

    def on_lift(self,operation,response):
        accepted,details=self.controller.request_lift(operation,time.monotonic())
        response.success=accepted;response.message=json.dumps(details)
        self.flush();self.publish_lift();return response

    def on_lift_stop(self,request,response):
        response.success=self.controller.stop_lift()
        response.message='stop requested; inspect /lift/state for board acknowledgement'
        self.flush();self.publish_lift();return response

    def publish_lift(self):
        if self.lift_pub is not None:
            self.lift_pub.publish(String(data=json.dumps(self.controller.lift.snapshot(time.monotonic()))))

    def drop_link(self,reason):
        if self.transport is not None:
            if self.controller.identified:
                try:self.transport.send('STOP')
                except OSError:pass
            self.transport.close();self.transport=None
        self.controller.disconnected(reason)
        self.publish_lift()
        self.next_connect=time.monotonic()+self.settings['reconnect_interval']
        self.get_logger().error(reason)

    def flush(self):
        lines=self.controller.take_output()
        if self.transport is None:return
        for line in lines:
            try:self.transport.send(line)
            except OSError as error:
                self.drop_link('serial_write_failed: '+str(error));return
            if line=='STOP' or line.startswith('V '):
                msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
                msg.header.frame_id='base_link'
                if line.startswith('V '):
                    x,y,w=map(int,line.split()[1:])
                    msg.twist.linear.x=x/1000.;msg.twist.linear.y=y/1000.;msg.twist.angular.z=w/1000.
                self.sent_pub.publish(msg)

    def step(self):
        now=time.monotonic()
        if self.transport is None:
            if now<self.next_connect:return
            self.next_connect=now+self.settings['reconnect_interval']
            try:
                self.port=find_port() if self.settings['port']=='auto' else self.settings['port']
                self.transport=SerialTransport(self.port)
            except OSError as error:
                if now-self.last_warning>=5.:
                    self.get_logger().warning(str(error));self.last_warning=now
                return
            self.controller.begin(now)
        try:
            for line in self.transport.read_lines():
                state=self.controller.receive(line,now)
                if state is not None:
                    record={**asdict(state),'received_ros_ns':self.get_clock().now().nanoseconds,
                            'received_monotonic_ns':time.monotonic_ns(),
                            'wheel_order':['M1','M2','M3','M4'],
                            'wheel_speed_mps':[v/1000. for v in state.speed_mm_s],
                            'physical_wheel_mapping_verified':False,'board_sample_timestamp_available':False}
                    self.state_pub.publish(String(data=json.dumps(record)))
        except (OSError,UnicodeError) as error:
            self.drop_link('serial_read_failed: '+str(error));return
        self.controller.tick(now);self.flush()
        self.publish_lift()
        if self.controller.phase=='REJECTED':self.drop_link(self.controller.latched_fault)

    def publish_status(self):
        self.publish_lift()
        c=self.controller;now=time.monotonic()
        values={'operator_control':c.operator_control,'phase':c.phase,'motion_enabled':c.enabled,'latched_fault':c.latched_fault,
                'reason':c.reason,'port':self.port,'firmware':c.identity if c.identified else '',
                'state_age_s':None if c.state_time is None else round(now-c.state_time,3),
                'command_age_s':None if c.target_time is None else round(now-c.target_time,3),
                'last_wheel_scaling':c.last_scale,'rejected_commands':c.rejected_commands,
                'fault_events':c.fault_events,'odometry_published':False,'lift_supported':c.lift is not None}
        status=DiagnosticStatus(name='chassis_bridge',hardware_id=c.identity)
        status.level=(DiagnosticStatus.ERROR if c.latched_fault else
                      DiagnosticStatus.WARN if c.phase!='READY' or not c.enabled else DiagnosticStatus.OK)
        status.message=c.latched_fault or c.reason
        status.values=[KeyValue(key=k,value=json.dumps(v)) for k,v in values.items()]
        msg=DiagnosticArray();msg.header.stamp=self.get_clock().now().to_msg();msg.status=[status]
        self.status_pub.publish(msg)

    def close(self):
        if self.transport is not None:
            if self.controller.identified:
                try:self.transport.send('STOP')
                except OSError:pass
            self.transport.close();self.transport=None


def main():
    rclpy.init();node=None
    try:
        node=ChassisBridge();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node is not None:node.close();node.destroy_node()
        rclpy.try_shutdown()
