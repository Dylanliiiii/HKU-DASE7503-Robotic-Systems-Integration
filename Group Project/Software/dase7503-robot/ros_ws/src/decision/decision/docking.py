"""Live rack-leg pickup feedback and short odometry-controlled rack segments."""
import math
import time
from dataclasses import dataclass
from .cargo_scene import compose, relative_pose


def anchor_target(map_pose, odom_pose, target):
    """Anchor a map target in continuous odom before starting the segment."""
    dx, dy = target[0]-map_pose[0], target[1]-map_pose[1]
    rotation = odom_pose[2]-map_pose[2]
    c, s = math.cos(rotation), math.sin(rotation)
    return (odom_pose[0]+c*dx-s*dy, odom_pose[1]+s*dx+c*dy,
            math.remainder(target[2]+rotation, math.tau))


def deskew_points(indexed_points, start_pose, end_pose, count, reverse=False):
    """Express all beams in the frame at the end of this scan.

    A LaserScan is acquired over one revolution. Interpolate measured odom
    translation/yaw over that revolution instead of treating it as one instant.
    Input XY points already include the static laser-to-base transform.
    MS200 clockwise=false reverses ranges by angle without reversing its
    positive time_increment; reverse=True restores acquisition order.
    """
    dyaw = math.remainder(end_pose[2]-start_pose[2], math.tau)
    result = []
    for index, point in indexed_points:
        fraction = index/max(1, count-1)
        if reverse:
            fraction = 1.-fraction
        pose = (start_pose[0]+fraction*(end_pose[0]-start_pose[0]),
                start_pose[1]+fraction*(end_pose[1]-start_pose[1]), start_pose[2]+fraction*dyaw)
        result.append(tuple(relative_pose(end_pose, compose(pose, [*point, 0.]))[:2]))
    return result


@dataclass(frozen=True)
class DockCommand:
    vx: float
    vy: float
    wz: float
    done: bool
    phase: str
    along_error: float
    lateral_error: float
    yaw_error: float


class ApproachResponse:
    """Bounded assistance after sustained weak response near a short goal.

    A normal start/stop keeps the original proportional curve. A slow axis
    must under-track for 500 ms before assistance is latched for that approach.
    The latch resets on direction change or entry into the inner dead zone.
    No integral can accumulate beyond the original distance-based braking cap.
    """
    def __init__(self, profile):
        if profile not in ('baseline', 'efficient'):
            raise ValueError('Unknown docking motion profile.')
        self.profile, self.clock = profile, time.monotonic
        self.slow_since, self.assisted, self.activations, self.quiet = {}, {}, {}, {}
        self.quiet_counts = {}

    def summary(self):
        return dict(weak_response_assists=dict(self.activations),
                    suppressed_command_updates=dict(self.quiet_counts))

    def stop(self, axis=None):
        if axis is None:
            self.slow_since.clear()
            self.assisted.clear()
        else:
            self.slow_since.pop(axis, None)
            self.assisted.pop(axis, None)

    def speed(self, axis, error, measured, gain, limit, deceleration, tolerance, quiet_tolerance=0.):
        nominal = StraightDock.braking_speed(error, gain, limit, deceleration, tolerance)
        if self.profile == 'baseline':
            return nominal
        if quiet_tolerance > 0.:
            # An axis already within its accepted band need not chase zero
            # while another axis finishes. Re-enable at the ORIGINAL bound;
            # once correcting, stop a little inside it to avoid noisy toggles.
            quiet = self.quiet.setdefault(axis, abs(error) <= quiet_tolerance)
            if quiet and abs(error) > quiet_tolerance:
                quiet = False
            elif not quiet and abs(error) <= .75*quiet_tolerance:
                quiet = True
            self.quiet[axis] = quiet
            if quiet:
                self.slow_since.pop(axis, None)
                self.assisted.pop(axis, None)
                if abs(nominal) > 1e-6:
                    self.quiet_counts[axis] = self.quiet_counts.get(axis, 0)+1
                return 0.
        angular = axis == 'yaw'
        sign = 1 if error > 0 else -1
        if (abs(error) > (.12 if angular else .06) or abs(error) <= tolerance*.5
                or self.assisted.get(axis, sign) != sign):
            self.slow_since.pop(axis, None)
            self.assisted.pop(axis, None)
            return nominal
        now = self.clock()
        # Do not treat stationary axes whose command is already zero as a
        # stall, nor a normally tracking axis as a reason to accelerate.
        if abs(nominal) > (.01 if angular else .003) and measured*sign < .5*abs(nominal):
            since = self.slow_since.setdefault(axis, now)
            if now-since >= .50 and axis not in self.assisted:
                self.assisted[axis] = sign
                self.activations[axis] = self.activations.get(axis, 0)+1
        else:
            self.slow_since.pop(axis, None)
        return StraightDock.braking_speed(error, gain, limit, deceleration, tolerance,
                                          (.12 if angular else .06) if axis in self.assisted else 0.)


class StraightDock:
    """Centre on the entrance line, then translate forward or backward.

    Commands pass through the existing smoother using the current speed profile.
    Position tolerances define arrival; there is no task deadline.
    """
    align_before_translation = True
    def __init__(self, target, linear=.30, angular=1.2,
                 position_tolerance=.012, yaw_tolerance=.04, fine_center=False,
                 motion_profile='baseline'):
        values = (*target, linear, angular, position_tolerance, yaw_tolerance)
        if not all(math.isfinite(v) for v in values) or min(
                linear, angular, position_tolerance, yaw_tolerance) <= 0:
            raise ValueError('Dock target/profile must be finite with positive speeds/tolerances.')
        self.target = tuple(target)
        self.linear, self.angular = linear, angular
        self.position_tolerance, self.yaw_tolerance = position_tolerance, yaw_tolerance
        self.phase = 'align'
        self.fine_center = fine_center
        self.aligned = False
        self.motion_profile = motion_profile
        self.response = ApproachResponse(motion_profile)

    @staticmethod
    def proportional(error, gain, limit):
        return max(-limit, min(limit, gain*error))

    @staticmethod
    def braking_speed(error, gain, limit, deceleration, tolerance, approach_speed=0.):
        # Account for a scan/control/smoother/drive delay before deceleration.
        # The old pure proportional law braked too late for the 0.3 m/s²
        # smoother: B overshot its centre and A's sideways segment oscillated.
        lag = .25
        remaining = max(0., abs(error)-tolerance*.5)
        stopping_limit = math.sqrt((deceleration*lag)**2+2*deceleration*remaining)-deceleration*lag
        # The efficient profile removes the proportional crawl only where the
        # ORIGINAL stopping envelope permits it. This is not a speed floor:
        # near the target the stopping limit still falls continuously to zero.
        return math.copysign(min(limit, max(gain*abs(error), approach_speed), stopping_limit), error)

    def command(self, pose, velocity=(0.,0.,0.)):
        if not all(math.isfinite(v) for v in (*pose, *velocity)):
            raise ValueError('Docking needs a finite odometry pose.')
        x, y, heading = self.target
        dx, dy = x-pose[0], y-pose[1]
        c, s = math.cos(heading), math.sin(heading)
        along, lateral = c*dx+s*dy, -s*dx+c*dy
        yaw = math.remainder(heading-pose[2], math.tau)
        # Alignment is a current geometric condition, not a latch. A slip or a
        # new rack observation can require lateral/yaw correction again.
        # Hysteresis avoids repeated align/translate switching at one threshold.
        if abs(lateral) <= self.position_tolerance and abs(yaw) <= self.yaw_tolerance:
            self.aligned = True
        elif abs(lateral) > self.position_tolerance+.006 or abs(yaw) > self.yaw_tolerance+.02:
            self.aligned = False
        self.phase = ('fine_center' if self.fine_center else 'translate'
                      if self.aligned or not self.align_before_translation else 'align')
        at_target = math.hypot(dx, dy) <= self.position_tolerance and abs(yaw) <= self.yaw_tolerance
        done = at_target and math.hypot(*velocity[:2]) <= .02 and abs(velocity[2]) <= .05
        if at_target:
            self.response.stop()
            return DockCommand(0., 0., 0., done, 'complete' if done else 'braking_at_target', along, lateral, yaw)
        # Inside the rack centre region, correct all three measured errors
        # together with lower gains; speed tends to zero with geometric error.
        forward_gain, lateral_gain, yaw_gain = ((.9, 1.2, 1.5) if self.fine_center else (1.4, 1.4, 1.5))
        rotation = heading-pose[2]
        cr, sr = math.cos(rotation), math.sin(rotation)
        forward_velocity, lateral_velocity = cr*velocity[0]+sr*velocity[1], -sr*velocity[0]+cr*velocity[1]
        # Two accepted translation axes still fit in the original radial
        # arrival circle: sqrt(2)*(position_tolerance/sqrt(2)) == tolerance.
        axis_tolerance = self.position_tolerance/math.sqrt(2.)
        if self.phase == 'align':
            self.response.stop('along')
        forward = self.response.speed('along', along, forward_velocity, forward_gain, self.linear,
                                      .20, self.position_tolerance, axis_tolerance) if self.phase != 'align' else 0.
        sideways = self.response.speed('lateral', lateral, lateral_velocity, lateral_gain, self.linear,
                                       .20, self.position_tolerance, axis_tolerance)
        # Target-heading translation rotated into the mecanum base frame.
        vx, vy = cr*forward-sr*sideways, sr*forward+cr*sideways
        scale = min(1., self.linear/max(math.hypot(vx, vy), 1e-12))
        return DockCommand(vx*scale, vy*scale, self.response.speed('yaw', yaw, velocity[2], yaw_gain,
                                                               self.angular, .55, self.yaw_tolerance, self.yaw_tolerance),
                           False, self.phase, along, lateral, yaw)


class OpenSpaceDock(StraightDock):
    """Refine XY and yaw together only in a checked, empty-chassis open area.

    Rack entry, placement and pillar passages retain their alignment gates.
    Arrival tolerances, per-axis braking and wheel-rest checks are unchanged.
    """
    align_before_translation = False


class SidewaysDock(StraightDock):
    """Centre fore/aft and heading before traversing a narrow sideways lane.

    StraightDock aligns the Y axis first for a forward rack entry. Reusing it
    for a narrow sideways passage carries the initial X error for the entire
    crossing. Here X/yaw alignment gates Y motion; small X errors continue to
    be corrected while crossing. Targets remain in the continuous odom frame.
    """
    def command(self, pose, velocity=(0.,0.,0.)):
        if not all(math.isfinite(v) for v in (*pose, *velocity)):
            raise ValueError('Sideways docking needs finite odometry feedback.')
        dx, dy = self.target[0]-pose[0], self.target[1]-pose[1]
        c, s = math.cos(self.target[2]), math.sin(self.target[2])
        along, lateral = c*dx+s*dy, -s*dx+c*dy
        yaw = math.remainder(self.target[2]-pose[2], math.tau)
        rotation = self.target[2]-pose[2]
        cr, sr = math.cos(rotation), math.sin(rotation)
        forward_velocity = cr*velocity[0]+sr*velocity[1]
        lateral_velocity = -sr*velocity[0]+cr*velocity[1]
        if abs(along) > self.position_tolerance+.006 or abs(yaw) > self.yaw_tolerance+.02:
            self.aligned = False
        elif (abs(along) <= self.position_tolerance and abs(yaw) <= self.yaw_tolerance
              and abs(forward_velocity) <= .02 and abs(velocity[2]) <= .05):
            self.aligned = True
        at_target = math.hypot(dx,dy) <= self.position_tolerance and abs(yaw) <= self.yaw_tolerance
        done = at_target and math.hypot(*velocity[:2]) <= .02 and abs(velocity[2]) <= .05
        if at_target:
            self.response.stop()
            return DockCommand(0.,0.,0.,done,'complete' if done else 'braking_at_target',along,lateral,yaw)
        axis_tolerance = self.position_tolerance/math.sqrt(2.)
        forward = self.response.speed('along',along,forward_velocity,1.4,
            min(self.linear,.04) if self.aligned else self.linear,.20,self.position_tolerance,axis_tolerance)
        if not self.aligned:
            self.response.stop('lateral')
        sideways = (self.response.speed('lateral',lateral,lateral_velocity,1.4,self.linear,
                    .20,self.position_tolerance,axis_tolerance) if self.aligned else 0.)
        vx,vy = cr*forward-sr*sideways,sr*forward+cr*sideways
        scale = min(1.,self.linear/max(math.hypot(vx,vy),1e-12))
        self.phase = 'sideways' if self.aligned else 'align_before_sideways'
        return DockCommand(vx*scale,vy*scale,self.response.speed('yaw',yaw,velocity[2],1.5,
                           self.angular,.55,self.yaw_tolerance,self.yaw_tolerance),
                           False,self.phase,along,lateral,yaw)


class QrAdjustment:
    """One tiny forward/backward move, measured from a fixed scan-stop origin.

    No sideways or rotation commands. Rack searches stay within 2cm; the END
    search explicitly allows 3cm. All targets share one fixed stop origin.
    """
    def __init__(self, origin, offset, linear=.03, *, end_search=False):
        if type(end_search) is not bool:
            raise ValueError('END search selection must be boolean.')
        limit = .03 if end_search else .02
        if (not all(math.isfinite(v) for v in (*origin,offset,linear))
                or abs(offset) > limit+1e-9 or not 0 < linear <= .04):
            raise ValueError('QR adjustment exceeds its finite 2cm rack / 3cm END offset or 4cm/s speed limit.')
        self.origin,self.offset,self.linear = tuple(origin),offset,linear
        self.along_envelope = limit+.01

    def command(self, pose, velocity=(0.,0.,0.)):
        if not all(math.isfinite(v) for v in (*pose,*velocity)):
            raise ValueError('QR adjustment requires finite odometry feedback.')
        x,y,yaw = relative_pose(self.origin,pose)
        if abs(x) > self.along_envelope or abs(y) > .008 or abs(yaw) > .04:
            raise RuntimeError('QR adjustment left its small search envelope; stopped without further searching.')
        remaining = self.offset-x
        arrived = abs(remaining) <= .0025
        done = arrived and math.hypot(*velocity[:2]) <= .01 and abs(velocity[2]) <= .03
        # Centimetre searches otherwise spend several seconds below useful
        # wheel response. Keep the same 3cm/s cap and braking envelope.
        speed = 0. if arrived else StraightDock.braking_speed(remaining,1.8,self.linear,.20,.0025)
        return DockCommand(speed,0.,0.,done,'complete' if done else 'qr_adjust',remaining,-y,-yaw)


class StraightExit:
    """Exit along the actual placement heading, with no lateral/yaw command."""
    direction = -1
    def __init__(self, start, distance_m=.36, linear=.20, motion_profile='baseline'):
        if not 0 < distance_m <= .60 or not 0 < linear <= .40:
            raise ValueError('Invalid straight exit distance/speed')
        self.start, self.distance, self.linear = tuple(start), distance_m, linear
        self.motion_profile = motion_profile
        self.response = ApproachResponse(motion_profile)

    def command(self, pose, velocity=(0.,0.,0.)):
        if not all(math.isfinite(v) for v in (*pose, *velocity)):
            raise ValueError('Straight exit needs finite odometry feedback.')
        relative = relative_pose(self.start, pose)
        remaining = self.distance-self.direction*relative[0]
        # A side slip/large heading change requires stopping, never aligning
        # sideways while the wheels are still between the dropped rack legs.
        if abs(relative[1]) > .025 or abs(relative[2]) > .08:
            raise RuntimeError('Straight exit drift exceeded clearance; stopped without lateral correction.')
        done = remaining <= .008 and math.hypot(*velocity[:2]) <= .02 and abs(velocity[2]) <= .05
        if remaining <= .008:
            self.response.stop()
        speed = 0. if remaining <= .008 else self.response.speed(
            'along',remaining,self.direction*velocity[0],1.4,self.linear,.20,.008)
        phase = 'forward_straight' if self.direction > 0 else 'reverse_straight'
        return DockCommand(self.direction*speed,0.,0.,done,'complete' if done else phase,
                           self.direction*remaining,-relative[1],-relative[2])


class ReverseExit(StraightExit):
    """The original reverse-only exit used by A/B/C and legacy plans."""


class ForwardExit(StraightExit):
    """Leave D towards the aisle after carrying it backwards into its slot."""
    direction = 1


@dataclass(frozen=True)
class LegFit:
    pose: tuple
    observed_legs: int
    mean_residual: float
    half_spacing: tuple | None = None


@dataclass(frozen=True)
class RackObservation:
    command: DockCommand
    fit: LegFit | None
    rack_odom: tuple | None
    rack_relative: tuple | None
    reason: str


class RackDock:
    """Close the pickup loop on new leg scans, using odom between scan/now.

    The map supplies only a detection seed. It never authorizes pickup. Rack
    estimates and targets stay in odom so AMCL corrections cannot move the
    short-range target. The +10 mm lift offset comes from the current CAD URDF
    and still requires physical measurement on the assembled vehicle. Within
    6 cm, fine centring adjusts fore/aft, lateral and yaw error at lower gains.
    Arrival requires a new observed centre within 7 mm and heading within .025
    rad; these are control targets, not measured hardware accuracy.
    """
    def __init__(self, nominal_odom, half_spacing=(.07, .174), leg_width=.025,
                 laser_origin=(.1209, 0.), lift_center=(.01, 0.),
                 linear=.30, angular=1.2, motion_profile='baseline'):
        self.rack_odom = tuple(nominal_odom)
        self.half_spacing, self.leg_width = half_spacing, leg_width
        self.laser_origin, self.lift_center = laser_origin, lift_center
        self.controller = StraightDock(nominal_odom, linear, angular, motion_profile=motion_profile)
        self.fine_radius = .06
        self.centering = StraightDock(nominal_odom, linear, angular,
                                      position_tolerance=.007, yaw_tolerance=.025,
                                      fine_center=True, motion_profile=motion_profile)
        self.last_stamp = None
        self.has_measurement = False

    @staticmethod
    def waiting(reason):
        return RackObservation(DockCommand(0., 0., 0., False, 'waiting_for_legs',
                                           0., 0., 0.), None, None, None, reason)

    def observe(self, points, scan_odom, current_odom, stamp, velocity=(0.,0.,0.)):
        """Accept one time-associated scan; lost/duplicate fits cannot finish."""
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.controller.response.stop()
            self.centering.response.stop()
            return self.waiting('new_scan_required')
        self.last_stamp = stamp
        fit = fit_rack_legs(points, relative_pose(scan_odom, self.rack_odom),
                            self.half_spacing, self.leg_width, self.laser_origin,
                            search_margin=.12 if self.has_measurement else .25,
                            max_deviation=.065 if self.has_measurement else .28,
                            max_yaw_deviation=.10 if self.has_measurement else .30,
                            min_legs=2 if self.has_measurement else 3)
        if fit is None:
            self.controller.response.stop()
            self.centering.response.stop()
            return self.waiting('rack_legs_unresolved')
        self.rack_odom = tuple(compose(scan_odom, fit.pose))
        self.has_measurement = True
        if fit.observed_legs >= 3 and fit.half_spacing is not None:
            self.half_spacing = fit.half_spacing
        # A centred platform has base_link behind the rack centre by lift_x.
        target = compose(self.rack_odom, [-self.lift_center[0], -self.lift_center[1], 0.])
        self.controller.target = self.centering.target = tuple(target)
        # Stage selection uses current observed geometry, never elapsed time
        # or a number of stable scans. Re-enter coarse alignment if displaced.
        near_centre = math.dist(target[:2], current_odom[:2]) <= self.fine_radius
        controller = self.centering if near_centre else self.controller
        (self.controller if near_centre else self.centering).response.stop()
        command = controller.command(current_odom, velocity)
        if not near_centre:
            command = DockCommand(command.vx, command.vy, command.wz, False,
                                  'coarse_entry' if command.phase == 'translate' else 'coarse_align',
                                  command.along_error, command.lateral_error, command.yaw_error)
        # Completion must be visible in this new physical observation, not only
        # predicted by wheel counts after the scan. No elapsed-time dwell.
        measured_target = compose(fit.pose, [-self.lift_center[0], -self.lift_center[1], 0.])
        observed_arrival = (math.hypot(*measured_target[:2]) <= self.centering.position_tolerance
                            and abs(measured_target[2]) <= self.centering.yaw_tolerance)
        if command.done and not observed_arrival:
            command = DockCommand(0., 0., 0., False, 'waiting_for_arrival_scan',
                                  command.along_error, command.lateral_error, command.yaw_error)
        return RackObservation(command, fit, self.rack_odom,
                               tuple(relative_pose(current_odom, self.rack_odom)), 'leg_observation')


def fit_rack_legs(points, nominal, half_spacing=(.07, .174), leg_width=.025, sensor_origin=(0., 0.),
                  search_margin=.12, max_deviation=.10, min_legs=2, max_yaw_deviation=.30):
    """Fit a nearby rack's entrance from at least two distinct legs.

    This local fit is seeded by the map; it is not a global rack detector.
    Initial acquisition needs three corners to resolve front/far rows and
    observe both sides. Their measured width is fitted with the pose. Tracking
    can use either a row or a same-side pair, retaining that observed width.
    Return None when the expected geometry is absent; the map seed is never
    an alternative completion signal.
    """
    hx, hy = half_spacing
    nx, ny, heading = nominal
    c, s = math.cos(heading), math.sin(heading)
    selected = []
    for x, y in points:
        if not math.isfinite(x) or not math.isfinite(y):
            continue
        dx, dy = x-nx, y-ny
        if abs(c*dx+s*dy) <= hx+search_margin and abs(-s*dx+c*dy) <= hy+search_margin:
            selected.append((x, y))
    # Connected point clusters also work across the scan's -pi/pi seam.
    clusters = []
    for point in selected:
        touching = [g for g in clusters if any(math.dist(point, q) <= .035 for q in g)]
        if not touching:
            clusters.append([point])
        else:
            group = [point]
            for old in touching:
                group.extend(old)
                clusters.remove(old)
            clusters.append(group)
    centres = []
    for group in clusters:
        if len(group) < 2 or max(math.dist(a, b) for a in group for b in group) > .065:
            continue
        x = sum(p[0] for p in group)/len(group)
        y = sum(p[1] for p in group)/len(group)
        # A scan observes the front surface rather than the middle of a leg.
        dx, dy = x-sensor_origin[0], y-sensor_origin[1]
        distance = math.hypot(dx, dy)
        if distance:
            x += leg_width/2*dx/distance
            y += leg_width/2*dy/distance
        centres.append((x, y))
    candidates = []
    for index, a in enumerate(centres):
        for b in centres[index+1:]:
            distance = math.dist(a, b)
            angle = math.atan2(b[1]-a[1], b[0]-a[0])
            seeds = []
            # Both measured corners may lie within the existing 35 mm
            # association error. Their spacing can differ by twice that.
            if abs(distance-2*hy) <= 2*.035:
                yaw = heading+math.remainder(angle-math.pi/2-heading, math.pi)
                for row in (-hx, hx):
                    seeds.append(((a[0]+b[0])/2-row*math.cos(yaw),
                                  (a[1]+b[1])/2-row*math.sin(yaw), yaw))
            # A tracked rack can also expose only two legs on the same side.
            # Retain the observed width learned from >=3 corners; this pair
            # alone cannot measure the hidden side or acquire a new rack.
            if min_legs <= 2 and abs(distance-2*hx) <= .04:
                yaw = heading+math.remainder(angle-heading, math.pi)
                for side in (-hy, hy):
                    seeds.append(((a[0]+b[0])/2+side*math.sin(yaw),
                                  (a[1]+b[1])/2-side*math.cos(yaw), yaw))
            for x, y, yaw in seeds:
                if (abs(math.remainder(yaw-heading, math.tau)) > max_yaw_deviation
                        or math.hypot(x-nx, y-ny) > max_deviation):
                    continue
                ca, sa = math.cos(yaw), math.sin(yaw)
                local = [(lx, ly) for lx in (-hx, hx) for ly in (-hy, hy)]
                expected = [(x+ca*lx-sa*ly, y+sa*lx+ca*ly) for lx, ly in local]
                pairs, used_local, used_observed = [], set(), set()
                edges = sorted((math.dist(e, observed), i, j)
                               for i, e in enumerate(expected) for j, observed in enumerate(centres))
                for error, i, j in edges:
                    if error <= .035 and i not in used_local and j not in used_observed:
                        pairs.append((local[i], centres[j]))
                        used_local.add(i); used_observed.add(j)
                if len(pairs) < min_legs:
                    continue
                # Three/four associated corners identify both rack sides.
                # Fit their width as observed, instead of pulling the centre
                # sideways to satisfy an inaccurate nominal width. With only
                # two corners, retain the previously observed dimensions.
                fitted_hy = hy
                for iteration in range(6 if len(pairs) >= 3 else 1):
                    scaled = [((a[0], math.copysign(fitted_hy, a[1])), b) for a,b in pairs]
                    ax = sum(a[0] for a, b in scaled)/len(scaled)
                    ay = sum(a[1] for a, b in scaled)/len(scaled)
                    bx = sum(b[0] for a, b in scaled)/len(scaled)
                    by = sum(b[1] for a, b in scaled)/len(scaled)
                    cross = sum((a[0]-ax)*(b[1]-by)-(a[1]-ay)*(b[0]-bx) for a,b in scaled)
                    dot = sum((a[0]-ax)*(b[0]-bx)+(a[1]-ay)*(b[1]-by) for a,b in scaled)
                    fitted_yaw = math.atan2(cross, dot)
                    fc, fs = math.cos(fitted_yaw), math.sin(fitted_yaw)
                    fx, fy = bx-fc*ax+fs*ay, by-fs*ax-fc*ay
                    if len(pairs) < 3 or iteration == 5:
                        break
                    upper = [-fs*b[0]+fc*b[1] for a,b in pairs if a[1] > 0]
                    lower = [-fs*b[0]+fc*b[1] for a,b in pairs if a[1] < 0]
                    measured_hy = (sum(upper)/len(upper)-sum(lower)/len(lower))/2
                    # Use only dimension changes supported by the same
                    # per-corner association tolerance, not arbitrary shapes.
                    fitted_hy = max(hy-.035, min(hy+.035, measured_hy))
                if (abs(math.remainder(fitted_yaw-heading, math.tau)) > max_yaw_deviation
                        or math.hypot(fx-nx, fy-ny) > max_deviation):
                    continue
                residual = sum(math.dist((fx+fc*a[0]-fs*a[1], fy+fs*a[0]+fc*a[1]), b)
                               for a,b in scaled)/len(scaled)
                candidates.append(((-len(pairs), residual+.2*math.hypot(fx-nx, fy-ny)),
                                   LegFit((fx, fy, fitted_yaw), len(pairs), residual, (hx, fitted_hy))))
    return min(candidates, key=lambda item: item[0])[1] if candidates else None
