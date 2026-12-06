"""Apply mode/wheel limits after smoothing, before the unchanged collision monitor."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from drive_policy import constrain

class Governor(Node):
    def __init__(self):
        super().__init__('drive_governor',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
        self.mode='dock';self.last=None
        self.output=self.create_publisher(Twist,'/cmd_vel_governed',10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String,'/mission/drive_mode',self.set_mode,qos)
        self.create_subscription(Twist,'/cmd_vel_smoothed',self.command,10)
        self.create_timer(.05,self.watchdog)

    def set_mode(self,msg):self.mode=msg.data

    def command(self,msg):
        self.last=self.get_clock().now().nanoseconds/1e9
        output=Twist()
        output.linear.x,output.linear.y,output.angular.z=constrain(msg.linear.x,msg.linear.y,msg.angular.z,self.mode)
        self.output.publish(output)

    def watchdog(self):
        now=self.get_clock().now().nanoseconds/1e9
        if self.last is None or now-self.last>.3 or now<self.last:
            self.output.publish(Twist())

def main():
    rclpy.init();node=Governor()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
