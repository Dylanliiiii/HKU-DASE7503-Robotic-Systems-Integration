import math,unittest,xml.etree.ElementTree as E
from pathlib import Path
from lidar_geometry import SCAN_ORIGIN,endpoint_in_base,reject_return
class LidarGeometryTests(unittest.TestCase):
    def ray(self,x,y):
        dx=x-SCAN_ORIGIN[0];dy=y-SCAN_ORIGIN[1];return math.hypot(dx,dy),math.atan2(dy,dx)
    def test_offset_used_in_actual_urdf(self):
        p=E.parse(Path(__file__).with_name('mission_robot.urdf'))
        self.assertEqual(tuple(map(float,p.find("joint[@name='scan_joint']/origin").get('xyz').split())),SCAN_ORIGIN)
    def test_cargo_legs_filtered_in_body_not_sensor_frame(self):
        for x in [-.07,.07]:
            for y in [-.174,.174]:
                d,a=self.ray(x,y);self.assertTrue(reject_return(d,a,True));self.assertFalse(reject_return(d,a,False))
    def test_actual_attachment_offset_and_heading_are_used(self):
        cargo=(.023,-.009,.08)
        for x in [-.07,.07]:
            for y in [-.174,.174]:
                bx=cargo[0]+math.cos(cargo[2])*x-math.sin(cargo[2])*y
                by=cargo[1]+math.sin(cargo[2])*x+math.cos(cargo[2])*y
                d,a=self.ray(bx,by)
                self.assertTrue(reject_return(d,a,True,cargo))
        d,a=self.ray(.023,.30)
        self.assertFalse(reject_return(d,a,True,cargo))
    def test_obstacles_outside_self_and_cargo_are_retained(self):
        for x,y in [(.3,0),(-.2,0),(.07,.25),(.22,.174)]:
            d,a=self.ray(x,y);self.assertFalse(reject_return(d,a,False));self.assertFalse(reject_return(d,a,True))
        d,a=self.ray(0,0);self.assertTrue(reject_return(d,a,False))
if __name__=='__main__':unittest.main()
