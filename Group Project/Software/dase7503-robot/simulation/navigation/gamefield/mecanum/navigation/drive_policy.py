"""Simulation envelope matching the requested physical field speed limits."""
import math

CAPS={'empty':.30,'loaded':.30,'dock':.30}
YAW_LIMIT=.60
WHEEL_RADIUS=.0325
HALF_SPAN=(.164+.159)/2
WHEEL_LIMIT=11.26  # 0.366 m/s wheel rim limit / 0.0325 m radius

def wheel_speeds(vx,vy,wz):
    return tuple((vx+sy*vy+sw*HALF_SPAN*wz)/WHEEL_RADIUS
                 for sy,sw in [(-1,-1),(1,1),(1,-1),(-1,1)])

def constrain(vx,vy,wz,mode):
    if mode not in CAPS or not all(math.isfinite(v) for v in (vx,vy,wz)):
        return (0,0,0)
    speed=math.hypot(vx,vy)
    wheel=max(map(abs,wheel_speeds(vx,vy,wz)))
    scale=min(1.,CAPS[mode]/max(speed,1e-12),YAW_LIMIT/max(abs(wz),1e-12),WHEEL_LIMIT/max(wheel,1e-12))
    return vx*scale,vy*scale,wz*scale

def travel_limit(mode,distance):
    if distance is None or not math.isfinite(distance):return .10
    return min(CAPS.get(mode,.10),math.sqrt(.08**2+2*.18*max(0.,distance-.07)))
