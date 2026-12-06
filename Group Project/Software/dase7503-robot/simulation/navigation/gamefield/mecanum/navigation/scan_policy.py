"""Temporary horizontal scan geometry, NOT a camera detector or 3-D visibility proof."""
import math
from drive_policy import CAPS,WHEEL_LIMIT,WHEEL_RADIUS

START_MARKER=(2.42,1.38)
START_SCAN=(2.75,1.30)
CAMERA_FORWARD=.12
HALF_FOV=math.radians(35)
SCAN_HOLD=.5

def rack_scan_point(position):return (position[0]+.32,position[1])

def approach_points(letter,position,strategy='reverse'):
    points=[rack_scan_point(position)]
    if letter in 'AC' and strategy=='reverse':points.insert(0,(position[0]-.32,position[1]))
    return points

def estimated_travel_time(points):
    if points is None or len(points)<2:return float('inf')
    total=0.
    for a,b in zip(points,points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];distance=math.hypot(dx,dy)
        if distance<1e-9:continue
        # Requested map heading is zero; diagonal wheel budget is shared.
        speed=min(CAPS['empty'],WHEEL_LIMIT*WHEEL_RADIUS*distance/(abs(dx)+abs(dy)))
        total+=distance/speed
    return total

def compare_approaches(paths):
    costs={name:estimated_travel_time(path) for name,path in paths.items()}
    # Reverse passage after west-side navigation includes slowing/settling.
    costs['reverse']=costs.get('reverse',float('inf'))+.64/CAPS['dock']+.5
    if all(not math.isfinite(v) for v in costs.values()):raise ValueError('Neither approach has a valid path')
    selected='direct' if costs.get('direct',float('inf'))<=costs['reverse']+.25 else 'reverse'
    return selected,costs

def marker_visible(body_pose,marker,width):
    x,y,yaw=body_pose
    cx,cy=x+CAMERA_FORWARD*math.cos(yaw),y+CAMERA_FORWARD*math.sin(yaw)
    # All temporary cards face world +x (the START side).
    if cx<=marker[0]:return False
    for side in [-.5,.5]:
        dx,dy=marker[0]-cx,marker[1]+side*width-cy
        forward=math.cos(yaw)*dx+math.sin(yaw)*dy
        lateral=-math.sin(yaw)*dx+math.cos(yaw)*dy
        if not (.03<forward<.8 and abs(math.atan2(lateral,forward))<HALF_FOV):return False
    return True
