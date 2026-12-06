"""Velocity targets with a deceleration envelope that the smoother can follow."""
import math
from drive_policy import YAW_LIMIT

def braking_speed(error,cap,gain,deceleration):
    distance=abs(error)
    if not all(math.isfinite(v) for v in (error,cap,gain,deceleration)) or min(cap,gain,deceleration)<=0:return 0.
    return math.copysign(min(cap,gain*distance,math.sqrt(2*deceleration*distance)),error)

def alignment_command(dx,dy,yaw_error,cap):
    distance=math.hypot(dx,dy)
    speed=braking_speed(distance,cap,5.,.18)
    return (speed*dx/max(distance,1e-12),speed*dy/max(distance,1e-12),
            braking_speed(yaw_error,YAW_LIMIT,4.,.4))
