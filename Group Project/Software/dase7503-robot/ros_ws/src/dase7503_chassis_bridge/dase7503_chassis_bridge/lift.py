"""Finite lift requests on the chassis UART. Completion is not position sensing."""
from dataclasses import asdict, dataclass
import uuid

RECOVERABLE_ERRORS = frozenset(('global_stop', 'cancelled', 'host_timeout'))


@dataclass(frozen=True)
class LiftState:
    boot: int
    id: int
    phase: str
    target: str
    estimate: str
    source: str
    complete: bool
    verified: bool
    fault: bool
    pulse_us: int
    duration_ms: int
    error: str


def parse_lift_state(line):
    words = line.split()
    if words[:2] != ['LIFT', 'STATE']:
        raise ValueError('not_lift_state')
    pairs = [word.split('=', 1) for word in words[2:]]
    names = set(LiftState.__dataclass_fields__)
    if any(len(p) != 2 for p in pairs):
        raise ValueError('malformed_lift_state')
    data = dict(pairs)
    if set(data) != names or len(pairs) != len(names):
        raise ValueError('lift_fields_mismatch')
    for name in ('boot', 'id', 'pulse_us', 'duration_ms', 'complete', 'verified', 'fault'):
        data[name] = int(data[name])
    if not all(0 <= data[k] <= 0xffffffff for k in ('boot', 'id')):
        raise ValueError('invalid_lift_id')
    if any(data[k] not in (0, 1) for k in ('complete', 'verified', 'fault')) or data['verified']:
        raise ValueError('unexpected_lift_sensor_feedback')
    if (data['phase'] not in ('idle', 'assumed', 'moving', 'complete', 'stopped', 'fault')
            or data['target'] not in ('none', 'up', 'down')
            or data['estimate'] not in ('unknown', 'up', 'down')
            or data['source'] not in ('unknown', 'manual', 'timed')
            or data['pulse_us'] not in (0, 1200, 2500)
            or data['duration_ms'] not in (2000, 5000)):  # 5000 = pre-2026-11-24 board
        raise ValueError('unexpected_lift_configuration')
    phase = data['phase']
    if bool(data['complete']) != (phase == 'complete'):
        raise ValueError('inconsistent_lift_completion')
    if bool(data['fault']) != (phase in ('fault', 'stopped')):
        raise ValueError('inconsistent_lift_fault')
    if phase in ('moving', 'complete'):
        if data['target'] not in ('up', 'down') or data['pulse_us'] != {'up': 1200, 'down': 2500}[data['target']]:
            raise ValueError('inconsistent_lift_target')
    if phase == 'complete' and (data['estimate'] != data['target'] or data['source'] != 'timed'):
        raise ValueError('inconsistent_lift_estimate')
    if phase == 'assumed' and (data['target'], data['estimate'], data['source'], data['pulse_us']) != ('down', 'down', 'manual', 0):
        raise ValueError('inconsistent_manual_initialization')
    if phase in ('idle', 'moving', 'stopped', 'fault') and (data['estimate'], data['source']) != ('unknown', 'unknown'):
        raise ValueError('unexpected_position_claim')
    for name in ('complete', 'verified', 'fault'):
        data[name] = bool(data[name])
    return LiftState(**data)


class LiftController:
    def __init__(self, feedback_timeout=.6, operator_control=False):
        self.feedback_timeout = feedback_timeout
        self.operator_control = bool(operator_control)
        self.state = None
        self.state_time = None
        self.pending = None
        self.last_result = None
        self.results = []
        self.outbox = []
        self.initialized = False
        self.reason = 'not_connected'
        self.session_id = uuid.uuid4().hex
        self.next_id = 1
        self.last_keep = -100.

    def begin(self):
        self.abort('connection_changed')
        self.state = self.state_time = None
        self.initialized = False
        self.outbox.clear()
        self.session_id = uuid.uuid4().hex
        self.reason = 'waiting_lift_state'

    def fresh(self, now):
        return self.state_time is not None and 0 <= now - self.state_time <= self.feedback_timeout

    def state_available(self, now):
        return self.state is not None and (self.operator_control or self.fresh(now))

    @property
    def busy(self):
        return self.pending is not None or (self.state is not None and self.state.phase == 'moving')

    def _finish(self, success, reason):
        if self.pending is not None:
            p = self.pending
            self.last_result = {k: p[k] for k in ('session_id', 'boot_id', 'request_id', 'operation')}
            self.last_result.update(success=success, reason=reason,
                                    command_completed=success and p['operation'] in ('UP', 'DOWN'),
                                    estimated_position=(self.state.estimate if success else 'unknown'),
                                    position_verified=False,
                                    source=(self.state.source if success else 'unknown'))
            self.results = (self.results + [self.last_result])[-16:]
            if success and p['operation'] == 'INIT':
                self.initialized = True
            if p['operation'] == 'RESET':
                self.initialized = False
            self.pending = None
        self.outbox = [line for line in self.outbox if line in ('STOP', 'LIFT STOP')]
        if not success:
            self.initialized = False
        self.reason = reason

    def abort(self, reason, *, stop_output=False):
        if self.busy:
            self._finish(False, reason)
            if not self.outbox:
                self.outbox.append('STOP')
        if stop_output:
            self.outbox = ['LIFT STOP']
        self.initialized = False
        self.reason = reason

    def disconnected(self, reason):
        self.abort(reason)
        self.state = self.state_time = None
        self.outbox.clear()

    def request(self, operation, now):
        if operation not in ('INIT', 'UP', 'DOWN', 'RESET'):
            return False, {'reason': 'invalid_operation'}
        if not self.state_available(now):
            return False, {'reason': 'fresh_lift_state_required'}
        if self.busy:
            return False, {'reason': 'lift_busy'}
        if operation == 'RESET':
            if not self.state.fault or self.state.error not in RECOVERABLE_ERRORS:
                return False, {'reason': 'recoverable_lift_fault_required'}
        elif self.state.fault:
            return False, {'reason': 'lift_fault_reboot_required'}
        # A powered board can still be holding after a bridge reconnect. Allow
        # lowering that load before asking the operator for a new low baseline.
        can_lower = operation == 'DOWN' and self.state.complete and self.state.estimate == 'up'
        if operation not in ('INIT', 'RESET') and not self.initialized and not can_lower:
            return False, {'reason': 'initialize_low_before_task'}
        request_id = max(self.next_id, self.state.id + 1)
        if request_id > 0xffffffff:
            return False, {'reason': 'request_ids_exhausted_reboot_required'}
        self.next_id = request_id + 1
        self.pending = dict(session_id=self.session_id, boot_id=self.state.boot,
                            request_id=request_id, operation=operation,
                            submitted_at=now, deadline=None if self.operator_control else now + 7.)
        self.last_result = None
        self.last_keep = now
        self.outbox.append(f'LIFT {operation} {request_id}')
        self.reason = 'awaiting_board'
        return True, {k: self.pending[k] for k in ('session_id', 'boot_id', 'request_id', 'operation')}

    def receive(self, line, now):
        """Return a fault reason for the shared chassis controller, or an empty string."""
        if line.startswith('LIFT REFUSED '):
            try:
                fields = dict(word.split('=', 1) for word in line.split()[2:])
                rid = int(fields['id'])
                reason = fields['reason']
            except (ValueError, KeyError):
                self.abort('malformed_lift_refusal')
                return 'malformed_lift_refusal'
            if self.pending and rid == self.pending['request_id']:
                self._finish(False, reason)
            return ''
        try:
            state = parse_lift_state(line)
        except (ValueError, OverflowError):
            self.abort('malformed_lift_state')
            return 'malformed_lift_state'
        rebooted = self.state is not None and state.boot != self.state.boot
        if rebooted:
            self.abort('board_restarted')
        self.state, self.state_time = state, now
        self.next_id = max(self.next_id, state.id + 1)
        if state.fault:
            # The old fault may be sampled while the nonmoving RESET is in flight.
            if self.pending and self.pending['operation']=='RESET' and state.id < self.pending['request_id']:
                return ''
            self._finish(False, state.error)
            return 'lift_' + state.error
        if rebooted:
            return 'board_restarted'
        p = self.pending
        if p is not None:
            if state.boot != p['boot_id'] or state.id > p['request_id']:
                self.abort('lift_request_replaced')
                return 'lift_request_replaced'
            if state.id == p['request_id']:
                expected = 'none' if p['operation']=='RESET' else 'down' if p['operation'] in ('INIT', 'DOWN') else 'up'
                if state.target != expected:
                    self.abort('lift_target_mismatch')
                    return 'lift_target_mismatch'
                if p['operation'] == 'INIT' and state.phase == 'assumed':
                    self._finish(True, 'manual_low_assumed')
                elif p['operation'] == 'RESET' and state.phase == 'idle' and state.pulse_us == 0:
                    self._finish(True, 'fault_reset_position_unknown')
                elif p['operation'] in ('UP', 'DOWN') and state.phase == 'complete':
                    self._finish(True, 'output_complete_position_estimated')
                elif state.phase == 'moving':
                    self.reason = 'moving'
        elif state.phase == 'moving':
            self.abort('unowned_lift_motion')
            return 'unowned_lift_motion'
        return ''

    def tick(self, now):
        if not self.operator_control and not self.fresh(now):
            self.abort('lift_feedback_timeout')
            return
        if self.pending is None:
            return
        if self.pending['deadline'] is not None and now > self.pending['deadline']:
            self.abort('lift_completion_timeout')
        elif self.pending['operation'] in ('UP', 'DOWN') and now - self.last_keep >= .2:
            self.outbox.append(f"LIFT KEEP {self.pending['request_id']}")
            self.last_keep = now

    def take_output(self):
        lines, self.outbox = self.outbox, []
        return lines

    def snapshot(self, now):
        fresh = self.fresh(now)
        available = self.state_available(now)
        known = available and self.initialized and not self.busy and not self.state.fault
        return dict(session_id=self.session_id, fresh=fresh, operator_control=self.operator_control,
                    state_age_s=None if self.state_time is None else now-self.state_time,
                    initialized=self.initialized and available,
                    busy=self.busy, estimated_position=self.state.estimate if known else 'unknown',
                    position_verified=False, reason=self.reason,
                    board=asdict(self.state) if self.state else None,
                    pending=self.pending, last_result=self.last_result, results=self.results)
