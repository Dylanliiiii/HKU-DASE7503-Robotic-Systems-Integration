#!/usr/bin/env python3
"""Navigation map and carried-rack laser filtering for the competition simulator."""
import copy,math,json
from lidar_geometry import reject_return
from photo_policy import CONFIG
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import Polygon,Point32

RACKS=[(1.122,0.535),(1.834,1.375),(1.328,1.685),(1.928,0.395)]

class Support(Node):
    def __init__(self):
        super().__init__('mission_support')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        self.carrying=False
        self.cargo_pose=(0.,0.,0.)
        self.standing=dict(zip('ABCD',RACKS))
        self.clean_map=None
        self.latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub=self.create_publisher(OccupancyGrid,'/navigation_map',self.latched)
        self.scan_pub=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
        self.footprint_pubs=[self.create_publisher(Polygon,t,10) for t in ['/local_costmap/footprint','/global_costmap/footprint']]
        self.create_subscription(OccupancyGrid,'/map',self.map_callback,self.latched)
        self.create_subscription(LaserScan,'/scan_raw',self.scan_callback,qos_profile_sensor_data)
        self.create_subscription(String,'/mission/cargo',self.cargo_callback,self.latched)
        self.create_subscription(String,'/mission/status',self.status_callback,self.latched)
        self.create_timer(.5,self.publish_footprint)

    def cargo_callback(self,msg):
        self.carrying=bool(msg.data)
        if msg.data:self.standing.pop(msg.data,None)
        self.publish_map()
        self.publish_footprint()

    def status_callback(self,msg):
        e=json.loads(msg.data)
        if e['state']=='CARGO_ALIGNMENT':self.cargo_pose=tuple(e['relative_pose'])
        if e['state']=='DROPPED':
            self.standing[e['rack']]=tuple(e['rack_pose'][1:3])
            self.publish_map()

    def publish_footprint(self):
        width=.20 if self.carrying else .095
        polygon=Polygon()
        polygon.points=[Point32(x=x,y=y,z=0.0) for x,y in [(.14,width),(.14,-width),(-.115,-width),(-.115,width)]]
        self.footprint_pubs[0].publish(polygon)
        # NavFn checks grid cells, not orientation-dependent rectangle corners.
        # Give the global planner the full circumscribed envelope; the local
        # controller retains the actual rectangle for full-footprint checking.
        radius=.25 if self.carrying else .175
        global_polygon=Polygon()
        global_polygon.points=[Point32(x=radius*math.cos(2*math.pi*i/32),y=radius*math.sin(2*math.pi*i/32),z=0.) for i in range(32)]
        self.footprint_pubs[1].publish(global_polygon)

    def map_callback(self,msg):
        # Remove historical rack legs, then overlay current known standing racks.
        # This is a navigation-only keepout envelope, not a solid physical rack.
        result=copy.deepcopy(msg)
        data=list(result.data)
        for xw,yw in RACKS:
            mx,my=2.7-xw,1.0-yw
            for dx in [-.07,.07]:
                for dy in [-.174,.174]:
                    for row in range(msg.info.height):
                        y=msg.info.origin.position.y+(row+.5)*msg.info.resolution
                        if abs(y-my-dy)>.06:continue
                        for col in range(msg.info.width):
                            x=msg.info.origin.position.x+(col+.5)*msg.info.resolution
                            if abs(x-mx-dx)<.06:data[row*msg.info.width+col]=0
        result.data=data
        self.clean_map=result
        self.publish_map()

    def publish_map(self):
        if self.clean_map is None:return
        result=copy.deepcopy(self.clean_map);data=list(result.data)
        for xw,yw in self.standing.values():
            mx,my=2.7-xw,1-yw
            for row in range(result.info.height):
                y=result.info.origin.position.y+(row+.5)*result.info.resolution
                if abs(y-my)>.195:continue
                for col in range(result.info.width):
                    x=result.info.origin.position.x+(col+.5)*result.info.resolution
                    if abs(x-mx)<.088:data[row*result.info.width+col]=100
        for card in (CONFIG['start'],CONFIG['end']):
            xw,yw,_=card['position'];mx,my=2.7-xw,1-yw
            for row in range(result.info.height):
                y=result.info.origin.position.y+(row+.5)*result.info.resolution
                for col in range(result.info.width):
                    x=result.info.origin.position.x+(col+.5)*result.info.resolution
                    if math.hypot(x-mx,y-my)<.11:data[row*result.info.width+col]=100
        result.data=data;self.map_pub.publish(result)

    def scan_callback(self,msg):
        msg=copy.deepcopy(msg)
        msg.ranges=[float('nan') if reject_return(r,msg.angle_min+i*msg.angle_increment,self.carrying,self.cargo_pose) else r
                    for i,r in enumerate(msg.ranges)]
        self.scan_pub.publish(msg)

def main():
    rclpy.init()
    node=Support()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':main()
