"""Bounded translational escape using actual footprint, raw scan and static grid.

No ROS dependencies. Unknown/occluded space is never permission to reverse.
The ordinary Nav2 envelope and soft costs are not collision geometry here.
"""
import math
from .cargo_scene import compose, relative_pose, convex_hull
from .cargo_scan import carried_leg_point


def inside(point, polygon):
    signs = []
    for a, b in zip(polygon, polygon[1:]+polygon[:1]):
        signs.append((b[0]-a[0])*(point[1]-a[1])-(b[1]-a[1])*(point[0]-a[0]))
    return min(signs) >= -1e-10 or max(signs) <= 1e-10


def distance(point, polygon):
    if inside(point, polygon):
        return 0.
    result = math.inf
    for a, b in zip(polygon, polygon[1:]+polygon[:1]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        t = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/(dx*dx+dy*dy)))
        result = min(result, math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy))
    return result


def overlaps(a, b):
    for polygon in (a, b):
        for p, q in zip(polygon, polygon[1:]+polygon[:1]):
            ax, ay = q[1]-p[1], p[0]-q[0]
            pa = [ax*x+ay*y for x,y in a]
            pb = [ax*x+ay*y for x,y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def grid_free(grid, pose, polygon):
    """Whole-cell intersection; unknown and outside the map remain blocked."""
    if grid is None or grid.info.resolution <= 0:
        return False
    info = grid.info
    o, q = info.origin.position, info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    poly = [relative_pose((o.x,o.y,yaw), compose(pose, [x,y,0.]))[:2] for x,y in polygon]
    res = info.resolution
    x0, x1 = (math.floor(f(p[0] for p in poly)/res) for f in (min,max))
    y0, y1 = (math.floor(f(p[1] for p in poly)/res) for f in (min,max))
    if x0 < 0 or y0 < 0 or x1 >= info.width or y1 >= info.height:
        return False
    if len(grid.data) != info.width*info.height:
        return False
    for y in range(y0,y1+1):
        for x in range(x0,x1+1):
            if grid.data[y*info.width+x] != 0 and overlaps(poly, [
                    [x*res,y*res],[(x+1)*res,y*res],[(x+1)*res,(y+1)*res],[x*res,(y+1)*res]]):
                return False
    return True


class RetreatPlanner:
    def __init__(self, scan, footprint, laser=(.1209,0.,0.), margin=.015, cargo_state=None):
        self.scan, self.footprint, self.laser = scan, footprint, laser
        self.margin = margin
        self.valid = (len(scan.ranges) >= 30 and math.isfinite(scan.angle_increment)
                      and scan.angle_increment > 0 and math.isfinite(scan.angle_min)
                      and 0 < scan.range_min < scan.range_max)
        self.points = []
        self.carried_leg_returns = 0
        self.last_rejection = None
        self.candidates = []
        if self.valid:
            for i,r in enumerate(scan.ranges):
                if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                    angle = scan.angle_min+i*scan.angle_increment+laser[2]
                    point = (laser[0]+r*math.cos(angle), laser[1]+r*math.sin(angle))
                    # Share the navigation mask; measured load size and observed
                    # scan spacing differ. Keep raw rays for visibility checks:
                    # a recognized leg still occludes anything behind it.
                    if carried_leg_point(point, cargo_state or {}):
                        self.carried_leg_returns += 1
                    elif not inside(point, footprint):
                        self.points.append(point)
        self.valid = self.valid and len(self.points) >= 30

    def visible(self, point):
        dx,dy = point[0]-self.laser[0],point[1]-self.laser[1]
        bearing = math.atan2(dy,dx)-self.laser[2]
        indices = [(bearing+k*math.tau-self.scan.angle_min)/self.scan.angle_increment for k in (-1,0,1)]
        indices = [i for i in indices if 0 <= i <= len(self.scan.ranges)-1]
        if not indices:
            return False
        index = round(indices[0])
        needed = math.hypot(dx,dy)+self.margin
        # Adjacent rays must both see beyond the swept edge. NaN, infinity,
        # chassis masking, zero and out-of-range readings mean unknown.
        full_circle = len(self.scan.ranges)*self.scan.angle_increment >= math.tau-1e-6
        for j in (index-1,index,index+1):
            if full_circle:
                j %= len(self.scan.ranges)
            if not 0 <= j < len(self.scan.ranges):
                return False
            r = self.scan.ranges[j]
            if not math.isfinite(r) or not self.scan.range_min <= r <= self.scan.range_max or r < needed:
                return False
        return True

    def polygon(self, offset):
        # Inflate the physical rectangle/hull by a small axis-wise margin.
        return convex_hull([[x+sx*self.margin+offset[0], y+sy*self.margin+offset[1]]
                            for x,y in self.footprint for sx in (-1,1) for sy in (-1,1)])

    def clearance(self, offset):
        poly = [[x+offset[0],y+offset[1]] for x,y in self.footprint]
        return min((distance(p,poly) for p in self.points), default=0.)

    def clear(self, offset, static_free=lambda poly: False):
        self.last_rejection = None
        if not self.valid:
            self.last_rejection = {'reason': 'invalid_scan'}
            return False
        n = max(1,math.ceil(math.hypot(*offset)/.005))
        initial_polygon = self.polygon((0.,0.))
        for step in range(n+1):
            poly = self.polygon((offset[0]*step/n,offset[1]*step/n))
            if not static_free(poly):
                self.last_rejection = {'reason': 'static_collision', 'step': step}
                return False
            for point in self.points:
                if inside(point,poly):
                    self.last_rejection = {'reason': 'observed_obstacle', 'step': step,
                                           'point_base': point}
                    return False
            for a,b in zip(poly,poly[1:]+poly[:1]):
                count=max(1,math.ceil(math.dist(a,b)/.005))
                for i in range(count+1):
                    p=(a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count)
                    if not inside(p,initial_polygon) and not self.visible(p):
                        self.last_rejection = {'reason': 'unobserved_swept_edge', 'step': step,
                                               'point_base': p}
                        return False
        return True

    def choose(self, distance_m, static_free):
        self.candidates = []
        initial = self.clearance((0.,0.))
        # Reverse first when equally useful; sideways is allowed on this mecanum
        # chassis. Never rotate near a rack or translate farther than requested.
        choices = [(-distance_m,0.), (0.,-distance_m), (0.,distance_m)]
        choices.sort(key=self.clearance, reverse=True)
        for delta in choices:
            endpoint = self.clearance(delta)
            improves = endpoint >= initial+.01
            clear = self.clear(delta,static_free) if improves else False
            self.candidates.append({'delta_base': delta, 'initial_clearance_m': initial,
                'endpoint_clearance_m': endpoint, 'clear': clear,
                'rejection': self.last_rejection if improves else {'reason': 'clearance_not_improved'}})
            if clear:
                return delta
        return None

    def diagnostic(self):
        return {'carried_leg_returns_excluded': self.carried_leg_returns,
                'external_points': len(self.points), 'scan_valid': self.valid,
                'candidates': self.candidates, 'last_rejection': self.last_rejection}
