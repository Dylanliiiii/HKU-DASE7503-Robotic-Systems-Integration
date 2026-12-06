"""Measured rack poses and the scene changes caused by a completed lift action."""
import copy
import math


def compose(base, relative):
    x, y, yaw = base
    rx, ry, ra = relative
    c, s = math.cos(yaw), math.sin(yaw)
    return [x+c*rx-s*ry, y+s*rx+c*ry, math.remainder(yaw+ra, math.tau)]


def relative_pose(base, target):
    x, y, yaw = base
    dx, dy = target[0]-x, target[1]-y
    c, s = math.cos(yaw), math.sin(yaw)
    return [c*dx+s*dy, -s*dx+c*dy, math.remainder(target[2]-yaw, math.tau)]


def reorient_loaded_base(reference, heading, attachment):
    """Change base heading while preserving the attached rack's XY centre.

    The plate/leg rectangle is symmetric under a half turn. Its measured
    base-relative offset is not: simply changing yaw would move the drop.
    """
    if not all(math.isfinite(v) for v in (*reference, heading, *attachment)):
        raise ValueError('Loaded reorientation needs finite poses.')
    if math.hypot(*attachment[:2]) > .03:
        raise ValueError('Reverse delivery requires a centred attachment within 3cm.')
    if abs(abs(math.remainder(heading-reference[2],math.tau))-math.pi) > .02:
        raise ValueError('Reverse delivery changes the reference heading by a half turn.')
    centre = compose(reference,attachment)
    rotated = compose((0.,0.,heading),attachment)
    return [centre[0]-rotated[0],centre[1]-rotated[1],heading]


def convex_hull(points):
    points = sorted(set(tuple(p) for p in points))
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    halves = []
    for ordered in (points, reversed(points)):
        hull = []
        for point in ordered:
            while len(hull) >= 2 and cross(hull[-2], hull[-1], point) <= 0:
                hull.pop()
            hull.append(point)
        halves.append(hull[:-1])
    return [list(p) for p in halves[0]+halves[1]]


def planner_footprint(actual_polygon, n=32):
    """Circumscribe the actual body/load by a regular global-planner polygon.

    NavFn uses an inscribed radius, so the returned polygon's inradius must
    equal the farthest actual vertex, not its circumradius. Ordinary Nav2 local
    and global control share it; direct docking keeps the actual geometry.
    Existing costmap padding is applied separately.
    """
    if not isinstance(n, int) or isinstance(n, bool) or n < 3:
        raise ValueError('Planner footprint needs at least three sides.')
    if len(actual_polygon) < 3 or any(
            len(point) != 2 or not all(math.isfinite(value) for value in point)
            for point in actual_polygon):
        raise ValueError('Actual footprint needs at least three finite [x,y] vertices.')
    radius = max(math.hypot(x, y) for x, y in actual_polygon)
    if radius <= 0:
        raise ValueError('Actual footprint must have nonzero extent.')
    vertex_radius = radius/math.cos(math.pi/n)
    return [[vertex_radius*math.cos(i*math.tau/n),
             vertex_radius*math.sin(i*math.tau/n)] for i in range(n)]


class CargoScene:
    def __init__(self, layout):
        self.layout = copy.deepcopy(layout)
        self.standing = copy.deepcopy(layout['racks'])
        self.rack_geometries = copy.deepcopy(layout.get('rack_geometries', {}))
        self.moved = set()
        self.attached = None
        self.revision = 0

    def record_rack_geometry(self, rack, half_spacing):
        """Keep a rack's observed leg centres through pickup, carrying and drop.

        Observed legs may enlarge the load envelope; they cannot make the
        configured top plate smaller. The original map geometry stays intact
        so its nominal leg pixels can still be erased after pickup.
        """
        if rack not in self.layout['racks']:
            raise ValueError(f'Unknown rack: {rack}')
        if len(half_spacing) != 2 or not all(math.isfinite(v) and v > 0 for v in half_spacing):
            raise ValueError('Rack half-spacing must contain two positive finite distances.')
        if self.layout.get('physical_geometry_measured'):
            # Lidar cluster spacing is an observation model, not a ruler. Keep
            # the measured physical plate/legs for maps and carried footprint;
            # retain the observed signature only for filtering attached returns.
            geometry = {
                'leg_half_spacing': list(self.layout['leg_half_spacing']),
                'rack_half_size': list(self.layout['rack_half_size']),
                'observed_leg_half_spacing': list(half_spacing),
            }
        else:
            geometry = {
                'leg_half_spacing': list(half_spacing),
                'rack_half_size': [max(nominal, observed+self.layout['leg_width']/2)
                                   for nominal, observed in zip(self.layout['rack_half_size'], half_spacing)],
            }
        if self.rack_geometries.get(rack) != geometry:
            self.rack_geometries[rack] = geometry
            self.revision += 1
        return copy.deepcopy(geometry)

    def pickup(self, rack, base_pose):
        rack_pose = self.standing.pop(rack)
        self.attached = {'rack': rack, 'relative_pose': relative_pose(base_pose, rack_pose)}
        self.moved.add(rack)
        self.revision += 1
        return self.snapshot()

    def drop(self, base_pose):
        rack = self.attached['rack']
        self.standing[rack] = compose(base_pose, self.attached['relative_pose'])
        self.attached = None
        self.revision += 1
        return self.snapshot()

    def snapshot(self):
        footprint = copy.deepcopy(self.layout['empty_footprint'])
        geometry = self.rack_geometries.get(self.attached['rack'], {}) if self.attached else {}
        half_spacing = geometry.get('observed_leg_half_spacing',
                                    geometry.get('leg_half_spacing', self.layout['leg_half_spacing']))
        half_size = geometry.get('rack_half_size', self.layout['rack_half_size'])
        if self.attached:
            hx, hy = half_size
            corners = [compose(self.attached['relative_pose'], [x, y, 0.])[:2]
                       for x, y in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))]
            footprint = convex_hull(footprint+corners)
        return {'revision': self.revision, 'standing': copy.deepcopy(self.standing),
                'moved': sorted(self.moved), 'attached': copy.deepcopy(self.attached),
                'footprint': footprint,
                'leg_half_spacing': copy.deepcopy(half_spacing),
                'rack_geometries': copy.deepcopy(self.rack_geometries),
                'leg_width': self.layout['leg_width'],
                'carried_leg_radius': self.layout['carried_leg_radius'],
                'rack_half_size': copy.deepcopy(half_size),
                'transit_rack_margin_m': self.layout.get('transit_rack_margin_m', 0.),
                'transit_map_policy': 'whole_standing_rack_envelopes',
                'pose_source': 'measured rack layout and AMCL base pose; load slip is not measured'}


def legs(pose, half_spacing):
    hx, hy = half_spacing
    return [compose(pose, [x, y, 0.])[:2] for x in (-hx, hx) for y in (-hy, hy)]


def update_navigation_grid(original, width, height, resolution, origin, layout, state,
                           docking_rack=None):
    """Draw whole standing racks for ordinary navigation; leave AMCL unchanged.

    Only completed pickups erase original leg patches. Every current standing
    rack is a solid oriented footprint plus its configured transit margin in
    this derived map. This prevents shortcuts between legs and increases
    exterior passing clearance without changing physical rack/load dimensions.

    ``docking_rack`` is an offline geometry-audit exception: it exposes only
    that rack's physical legs to check controlled entry/exit. CargoSupport never
    passes it; the published Nav2 map always blocks every standing rack.
    """
    data = list(original)
    ox, oy = origin[:2]
    angle = origin[2] if len(origin) > 2 else 0.
    c, s = math.cos(angle), math.sin(angle)
    def patch(cx, cy, radius, value, square=False, yaw=0.):
        dx, dy = cx-ox, cy-oy
        gx, gy = (c*dx+s*dy)/resolution, (-s*dx+c*dy)/resolution
        cells = math.ceil(radius*math.sqrt(2)/resolution)+1
        ca, sa = math.cos(yaw), math.sin(yaw)
        for row in range(max(0, int(gy)-cells), min(height, int(gy)+cells+1)):
            for col in range(max(0, int(gx)-cells), min(width, int(gx)+cells+1)):
                x = ox+c*(col+.5)*resolution-s*(row+.5)*resolution-cx
                y = oy+s*(col+.5)*resolution+c*(row+.5)*resolution-cy
                inside = (max(abs(ca*x+sa*y), abs(-sa*x+ca*y)) <= radius
                          if square else math.hypot(x, y) <= radius)
                if inside:
                    data[row*width+col] = value
    for rack in state['moved']:
        for x, y in legs(layout['racks'][rack], layout.get('map_leg_half_spacing', layout['leg_half_spacing'])):
            patch(x, y, layout['map_leg_radius'], 0)
    def rack_envelope(pose, half_size):
        # Separating-axis test between the rack rectangle and an entire grid
        # cell. Mark even intersected edge cells, including rotated rectangles.
        cx, cy, yaw = pose
        hx, hy = half_size
        margin = layout.get('transit_rack_margin_m', 0.)
        if not math.isfinite(margin) or margin < 0:
            raise ValueError('Transit rack margin must be finite and nonnegative.')
        hx, hy = hx+margin, hy+margin
        dx, dy = cx-ox, cy-oy
        gx, gy = c*dx+s*dy, -s*dx+c*dy
        ca, sa = math.cos(yaw-angle), math.sin(yaw-angle)
        ex, ey = abs(ca)*hx+abs(sa)*hy, abs(sa)*hx+abs(ca)*hy
        half = resolution/2
        projected_half = half*(abs(ca)+abs(sa))
        for row in range(max(0, math.floor((gy-ey)/resolution)-1),
                         min(height, math.floor((gy+ey)/resolution)+2)):
            for col in range(max(0, math.floor((gx-ex)/resolution)-1),
                             min(width, math.floor((gx+ex)/resolution)+2)):
                x, y = (col+.5)*resolution-gx, (row+.5)*resolution-gy
                if (abs(x) <= ex+half+1e-12 and abs(y) <= ey+half+1e-12
                        and abs(ca*x+sa*y) <= hx+projected_half+1e-12
                        and abs(-sa*x+ca*y) <= hy+projected_half+1e-12):
                    data[row*width+col] = 100

    # Keep the physical legs for the explicit dock audit, then draw the full
    # transit envelope for all other racks, including previously delivered ones.
    for rack, pose in state['standing'].items():
        geometry = state.get('rack_geometries', {}).get(rack, {})
        half_spacing = geometry.get('leg_half_spacing', layout['leg_half_spacing'])
        half_size = geometry.get('rack_half_size', layout['rack_half_size'])
        for x, y in legs(pose, half_spacing):
            patch(x, y, layout['leg_width']/2+resolution/2, 100, square=True, yaw=pose[2])
        if rack != docking_rack:
            rack_envelope(pose, half_size)
    return data
