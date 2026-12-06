"""Front-mounted scan coordinates from car.STEP (metres, wheel-midpoint frame)."""
import math
SCAN_ORIGIN=(.1209,0.,.03875)
def endpoint_in_base(distance,angle):
    return (SCAN_ORIGIN[0]+distance*math.cos(angle),SCAN_ORIGIN[1]+distance*math.sin(angle))
def reject_return(distance,angle,carrying,cargo_pose=(0.,0.,0.)):
    if not math.isfinite(distance):return False
    x,y=endpoint_in_base(distance,angle)
    # Conservative self envelope at the low scan plane; never substitute free space.
    if -.101<=x<=.141 and abs(y)<=.056:return True
    if not carrying:return False
    cx,cy,yaw=cargo_pose
    dx,dy=x-cx,y-cy
    x,y=math.cos(yaw)*dx+math.sin(yaw)*dy,-math.sin(yaw)*dx+math.cos(yaw)*dy
    return any(math.hypot(x-dx,y-dy)<.04 for dx in [-.07,.07] for dy in [-.174,.174])
