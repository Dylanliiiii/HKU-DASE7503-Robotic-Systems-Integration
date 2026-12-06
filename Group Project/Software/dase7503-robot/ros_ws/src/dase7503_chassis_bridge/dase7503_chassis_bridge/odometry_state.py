"""Wheel integration with bounded recovery using cumulative encoder feedback."""
from dataclasses import dataclass
import math

from .protocol import TURN_ARM_M

MAX_GAP_NS = 350_000_000
RECOVERY_GAP_NS = 2_000_000_000
SETTLE_NS = 600_000_000
METRES_PER_COUNT = .065 * math.pi / 1040.


@dataclass(frozen=True)
class Sample:
    mono: int
    wall: int
    idle: bool
    fault: bool
    velocity: tuple
    counts: tuple | None
    boot: int | None


def from_record(record):
    speeds = record['speed_mm_s']
    if len(speeds) != 4 or not all(math.isfinite(v) for v in speeds):
        raise ValueError('Invalid wheel speeds')
    fl, rl, fr, rr = (0. if abs(v) <= 2 else v / 1000. for v in speeds)
    velocity = ((fl+rl+fr+rr)/4, (-fl+rl+fr-rr)/4, (-fl-rl+fr+rr)/(4*TURN_ARM_M))
    counts, boot = record.get('encoder_counts'), record.get('boot_id')
    if counts is not None:
        if len(counts)!=4 or not all(type(n) is int for n in counts) or type(boot) is not int:
            raise ValueError('Invalid cumulative encoder feedback')
        counts = tuple(counts)
    idle = not record['active'] and not any(record['command']) and not any(record['target_mm_s']) and not any(velocity)
    drive_fault = record.get('drive_fault')
    return Sample(record['received_monotonic_ns'], record['received_ros_ns'], idle,
                  record['fault'] if drive_fault is None else drive_fault, velocity, counts, boot)


class OdometryState:
    def __init__(self, operator_control=False):
        self.operator_control = bool(operator_control)
        self.x = self.y = self.yaw = 0.
        self.prev = None
        self.armed = False
        self.enabled = None
        self.enabled_at = 0
        self.paused = self.failed = False
        self.idle_since = None
        self.recovery_last = 0
        self.reason = 'waiting_stationary_origin'
        self.recoveries = 0

    def set_enabled(self, enabled, now):
        self.enabled, self.enabled_at = bool(enabled), now
        self.armed |= bool(enabled)

    def fail(self, reason):
        self.failed = True
        self.reason = reason

    def gap(self):
        if not self.armed and self.x == self.y == self.yaw == 0.:
            self.prev = None
            self.reason = 'waiting_stationary_origin'
        else:
            self.paused = True
            self.reason = 'feedback_gap_waiting_for_stop'

    def check_gap(self, now):
        if self.operator_control:return
        if not self.failed and self.prev and now-self.prev.mono > MAX_GAP_NS:
            self.gap()

    def integrate(self, sample, dt):
        if sample.counts is not None and self.prev.counts is not None:
            ds = [(a-b)*METRES_PER_COUNT for a,b in zip(sample.counts,self.prev.counts)]
            if not self.operator_control and any(abs(d) > .50*dt+.01 for d in ds):
                self.fail('implausible_encoder_delta')
                return False
            fl, rl, fr, rr = ds
            dx, dy, dyaw = (fl+rl+fr+rr)/4, (-fl+rl+fr-rr)/4, (-fl-rl+fr+rr)/(4*TURN_ARM_M)
        else:
            dx, dy, dyaw = ((a+b)*.5*dt for a,b in zip(self.prev.velocity,sample.velocity))
        heading = self.yaw+dyaw/2
        self.x += dx*math.cos(heading)-dy*math.sin(heading)
        self.y += dx*math.sin(heading)+dy*math.cos(heading)
        self.yaw = math.remainder(self.yaw+dyaw, math.tau)
        self.prev = sample
        return True

    def accept_operator(self, sample):
        # Cumulative counts retain displacement across delayed/dropped packets.
        # Do not permanently stop odom for timing jitter, wall-clock changes or
        # a velocity-based plausibility estimate. A reboot really breaks count
        # continuity and remains explicit rather than inventing displacement.
        if self.failed:return False
        if sample.fault:
            self.fail('board_fault_requires_relocalization')
            return False
        if sample.counts is None:
            self.reason = 'waiting_cumulative_encoders'
            return False
        if self.prev is not None and sample.boot != self.prev.boot:
            self.fail('board_restarted_requires_relocalization')
            return False
        if self.prev is None:
            self.prev = sample
            self.reason = 'tracking_encoder_totals'
            return True
        dt_ns = sample.mono-self.prev.mono
        if dt_ns < 0:
            self.reason = 'out_of_order_sample_ignored'
            return False
        if not sample.idle:self.armed = True
        accepted = self.integrate(sample, dt_ns/1e9)
        self.reason = 'tracking_encoder_totals'
        return accepted

    def accept(self, sample, now):
        if self.operator_control:return self.accept_operator(sample)
        if self.failed or not 0 <= now-sample.mono <= MAX_GAP_NS:
            return False
        if sample.fault:
            self.fail('board_fault_requires_relocalization')
            return False
        if not sample.idle:self.armed = True
        if self.prev is None:
            if not sample.idle:return False
            self.prev = sample
            self.reason = 'tracking'
            return True
        dt_ns = sample.mono-self.prev.mono
        if dt_ns < 2_000_000:return False
        if sample.boot != self.prev.boot:
            self.fail('board_restarted_requires_relocalization')
            return False
        if abs((sample.wall-self.prev.wall)-dt_ns) > 50_000_000:
            self.fail('clock_jump_requires_relocalization')
            return False
        if dt_ns > MAX_GAP_NS:self.gap()
        if self.prev is None:
            return self.accept(sample, now)
        if self.paused:
            # Do not guess motion across a gap from two instantaneous velocities.
            if sample.counts is None or self.prev.counts is None:
                self.fail('encoder_totals_required_for_recovery')
                return False
            if dt_ns > RECOVERY_GAP_NS:
                self.fail('long_gap_requires_relocalization')
                return False
            if sample.mono-self.recovery_last > MAX_GAP_NS:self.idle_since = None
            self.recovery_last = sample.mono
            if not sample.idle or self.enabled is not False or now-self.enabled_at > 650_000_000:
                self.idle_since = None
                return False
            self.idle_since = now if self.idle_since is None else self.idle_since
            if now-self.idle_since < SETTLE_NS:return False
            if not self.integrate(sample,dt_ns/1e9):return False
            self.paused = False
            self.idle_since = None
            self.recoveries += 1
            self.reason = 'recovered_from_encoder_totals'
            return True
        return self.integrate(sample,dt_ns/1e9)
