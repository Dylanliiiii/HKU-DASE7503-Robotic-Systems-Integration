"""Shared, narrow classifier for returns from the currently carried rack.

Classification removes self endpoints, never supplies free space behind them.
Use observed leg spacing for this sensor mask, not for physical load geometry.
"""
import math


def carried_leg_point(point, state):
    attached = state.get('attached')
    if not attached or not all(math.isfinite(v) for v in point):
        return False
    rx, ry, yaw = attached['relative_pose']
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = point[0]-rx, point[1]-ry
    x, y = c*dx+s*dy, -s*dx+c*dy
    hx, hy = state['leg_half_spacing']
    return any(math.hypot(x-lx, y-ly) <= state['carried_leg_radius']
               for lx in (-hx, hx) for ly in (-hy, hy))


def hits_carried_leg(distance, angle, state, laser_x=.1209, laser_y=0., laser_yaw=0.):
    if not math.isfinite(distance) or distance < 0 or not math.isfinite(angle):
        return False
    return carried_leg_point((laser_x+distance*math.cos(angle+laser_yaw),
                              laser_y+distance*math.sin(angle+laser_yaw)), state)
