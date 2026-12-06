"""Photo-based candidate geometry; never a real-camera decoding claim."""
import json, math
from pathlib import Path
from scan_policy import CAMERA_FORWARD, HALF_FOV, estimated_travel_time
CONFIG=json.loads(Path(__file__).with_name('photo_assumptions.json').read_text())
def angle(x):return math.atan2(math.sin(x),math.cos(x))
def visible(pose, marker, width, normal_yaw, height):
    x,y,yaw=pose;c=CONFIG
    cx=x+CAMERA_FORWARD*math.cos(yaw);cy=y+CAMERA_FORWARD*math.sin(yaw)
    if (cx-marker[0])*math.cos(normal_yaw)+(cy-marker[1])*math.sin(normal_yaw)<=0:return False
    ray=math.atan2(cy-marker[1],cx-marker[0])
    if abs(angle(ray-normal_yaw))>c['max_incidence_angle']:return False
    for side in [-.5,.5]:
        px=marker[0]-math.sin(normal_yaw)*width*side
        py=marker[1]+math.cos(normal_yaw)*width*side
        dx,dy=px-cx,py-cy;forward=math.cos(yaw)*dx+math.sin(yaw)*dy
        lateral=-math.sin(yaw)*dx+math.cos(yaw)*dy
        if not (.03<forward<.8 and abs(math.atan2(lateral,forward))<HALF_FOV):return False
        for vertical in [-.5,.5]:
            elevation=math.atan2(height+vertical*width-c['camera_height'],math.hypot(dx,dy))
            if abs(elevation-c['camera_pitch'])>=c['vertical_half_fov']:return False
    return True

def rack_options(x,y):
    d=CONFIG['scan_offset']
    return {'east':{'point':(x+d,y),'yaw':math.pi,'marker':(x+CONFIG['rack_marker_face_offset'],y),'normal':0.},
            'west':{'point':(x-d,y),'yaw':0.,'marker':(x-CONFIG['rack_marker_face_offset'],y),'normal':math.pi}}

def choose(paths,options,current_yaw):
    # Same rack centre/drop for either side; retain heading under load so no
    # loaded rotation is required. Charge the initial empty-body turn explicitly.
    costs={k:estimated_travel_time(v)+abs(angle(options[k]['yaw']-current_yaw))/.50 for k,v in paths.items()}
    finite={k:v for k,v in costs.items() if math.isfinite(v)}
    if not finite:raise RuntimeError('No reachable scan face')
    return min(finite,key=finite.get),costs
