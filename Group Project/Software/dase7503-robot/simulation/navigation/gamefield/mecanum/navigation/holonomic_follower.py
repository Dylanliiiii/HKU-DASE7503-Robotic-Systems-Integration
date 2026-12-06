"""Follow a collision-planned polyline while preserving requested body heading.

Input is localized map pose and a Nav2 path, never Gazebo ground truth.
The existing smoother, wheel governor and lidar collision monitor remain downstream.
"""
import math
from alignment_policy import braking_speed
from drive_policy import YAW_LIMIT

def complete_goal_path(points, goal, segment_free):
    """Connect a tolerated NavFn endpoint to the exact goal only through free space.

    NavFn may stop up to 5 cm short, outside the mission's 4.5 cm arrival
    threshold. Keep its obstacle detours and validate only this final segment
    against the fresh inflated costmap. Never bridge a larger planning gap.
    """
    if len(points) < 2:
        return points
    gap = math.dist(points[-1], goal)
    if 1e-6 < gap <= .05 + 1e-6 and segment_free(points[-1], goal):
        return [*points, tuple(goal)]
    return points

def projection(points,position):
    x,y=position[:2];nearest=None;distance=float('inf')
    for i,(a,b) in enumerate(zip(points,points[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1];length=dx*dx+dy*dy
        u=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/max(length,1e-12)))
        q=(a[0]+u*dx,a[1]+u*dy);d=math.hypot(x-q[0],y-q[1])
        if d<distance:distance=d;nearest=(i,q)
    return nearest

def remaining_distance(points,position):
    if len(points)<2:return float('inf')
    i,q=projection(points,position)
    return math.dist(position[:2],q)+math.dist(q,points[i+1])+sum(math.dist(a,b) for a,b in zip(points[i+1:],points[i+2:]))

def command(points,position,yaw_goal,cap,segment_free=lambda a,b:True):
    if len(points)<2 or not all(math.isfinite(v) for p in points for v in p) or not all(math.isfinite(v) for v in (*position,yaw_goal,cap)):
        return (0.,0.,0.)
    x,y,yaw=position;i,q=projection(points,position);target=None
    # Reject shortcuts across inflated obstacles; shrink the preview at corners.
    for remaining in [.30,.25,.20,.16,.12,.08,.06,.04,.02,.01]:
        candidate=q
        for end in points[i+1:]:
            length=math.dist(candidate,end)
            if length>=remaining:
                candidate=(candidate[0]+remaining*(end[0]-candidate[0])/length,candidate[1]+remaining*(end[1]-candidate[1])/length);break
            remaining-=length;candidate=end
        if segment_free((x,y),candidate):target=candidate;break
    if target is None:return (0.,0.,0.)
    dx,dy=target[0]-x,target[1]-y;norm=math.hypot(dx,dy)
    goal_distance=math.hypot(points[-1][0]-x,points[-1][1]-y)
    speed=min(cap,math.sqrt(.06**2+2*.18*max(0.,goal_distance-.045)),4*norm)
    wx,wy=speed*dx/max(norm,1e-12),speed*dy/max(norm,1e-12)
    error=math.atan2(math.sin(yaw_goal-yaw),math.cos(yaw_goal-yaw))
    return (math.cos(yaw)*wx+math.sin(yaw)*wy,-math.sin(yaw)*wx+math.cos(yaw)*wy,braking_speed(error,YAW_LIMIT,4.,.4))
