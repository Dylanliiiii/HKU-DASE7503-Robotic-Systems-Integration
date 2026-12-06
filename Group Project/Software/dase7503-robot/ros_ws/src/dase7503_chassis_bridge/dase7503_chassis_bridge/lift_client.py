"""Nonblocking navigation helper. Spin the owning ROS node to advance futures."""
from dataclasses import dataclass
import json
import time


class LiftError(RuntimeError):
    pass


@dataclass(frozen=True)
class LiftResult:
    request_id: int
    operation: str
    command_completed: bool
    estimated_position: str
    source: str
    position_verified: bool = False


class LiftClient:
    def __init__(self, node, operator_control=False):
        from rclpy.task import Future
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        self.operator_control = bool(operator_control)
        self._future_type = Future
        self._request_type = Trigger.Request
        self._clients = {op: node.create_client(Trigger, '/lift/' + name)
                         for op, name in (('INIT', 'initialize_low'), ('UP', 'up'),
                                          ('DOWN', 'down'), ('STOP', 'stop'), ('RESET', 'reset_fault'))}
        self._chassis_stop = node.create_client(Trigger, '/chassis/stop')
        self._subscription = node.create_subscription(String, '/lift/state', self._on_state, 10)
        self._timer = node.create_timer(.1, self._tick)
        self._job = None
        self._state = None
        self._state_time = None

    def begin_task(self):
        """Operator has placed the platform at its calibrated low position; emits no PWM."""
        return self._request('INIT')

    def reset_fault(self):
        """Clear a recoverable lift interruption without motion; position stays unknown.

        Afterwards reset the chassis fault, confirm the platform is low, and call begin_task.
        """
        return self._request('RESET')

    def raise_platform(self):
        """Start 1200 us PWM; future resolves when the board reports finite PWM output completion."""
        return self._request('UP')

    def lower_platform(self):
        """Send the configured DOWN pulse; resolve on board output completion."""
        return self._request('DOWN')

    def stop(self):
        """Cancel the pending future and explicitly cut lift PWM, including a hold."""
        if self._job is not None:
            self._fail('cancelled')
        return self._send_stop(release_hold=True)

    def _send_stop(self, *, release_hold=False):
        client = self._clients['STOP'] if release_hold else self._chassis_stop
        if client.service_is_ready():
            return client.call_async(self._request_type())
        future = self._future_type()
        future.set_exception(LiftError('lift_stop_service_unavailable' if release_hold
                                       else 'chassis_stop_service_unavailable'))
        return future

    def get_status(self):
        """Return local feedback, masking position when the ROS state stream is stale."""
        if self._state_time is None or (not self.operator_control and time.monotonic() - self._state_time > .7):
            return {'fresh': False, 'estimated_position': 'unknown', 'position_verified': False}
        return dict(self._state)

    def _request(self, operation):
        future = self._future_type()
        if self._job is not None:
            future.set_exception(LiftError('another_lift_request_pending'))
            return future
        client = self._clients[operation]
        if not client.service_is_ready():
            future.set_exception(LiftError('lift_service_unavailable'))
            return future
        now = time.monotonic()
        job = dict(future=future, operation=operation, ticket=None,
                   submitted_at=now, deadline=None if self.operator_control else now + 8.)
        self._job = job
        try:
            rpc = client.call_async(self._request_type())
            rpc.add_done_callback(lambda reply: self._accepted(job, reply))
        except Exception as error:
            self._fail('lift_service_failed: ' + str(error))
        return future

    def _accepted(self, job, reply):
        if self._job is not job:
            return
        try:
            response = reply.result()
            if not response.success:
                self._fail('lift_request_rejected: ' + response.message)
                return
            ticket = json.loads(response.message)
            if (not all(k in ticket for k in ('session_id', 'boot_id', 'request_id', 'operation'))
                    or ticket['operation'] != job['operation']):
                raise ValueError('invalid_request_ticket')
            job['ticket'] = ticket
        except Exception as error:
            self._fail('lift_service_failed: ' + str(error))
            self._send_stop()
            return
        self._check_result()

    def _on_state(self, message):
        try:
            state = json.loads(message.data)
            if not isinstance(state, dict) or state.get('position_verified') is not False:
                return
        except (ValueError, TypeError):
            return
        self._state, self._state_time = state, time.monotonic()
        self._check_result()

    def _check_result(self):
        job = self._job
        if not job or job['ticket'] is None or self._state is None:
            return
        if self._state_time < job['submitted_at']:
            return
        ticket = job['ticket']
        state = self.get_status()
        # A stored success from before a disconnect cannot complete a current request.
        if not self.operator_control and not state.get('fresh'):
            self._fail('lift_feedback_unavailable')
            self._send_stop()
            return
        if state.get('session_id') != ticket['session_id']:
            self._fail('lift_connection_changed')
            self._send_stop()
            return
        board = state.get('board') or {}
        if board.get('boot') != ticket['boot_id']:
            self._fail('lift_board_restarted')
            self._send_stop()
            return
        for result in reversed(state.get('results', [])):
            if not all(result.get(k) == ticket[k] for k in ('session_id', 'boot_id', 'request_id', 'operation')):
                continue
            if not result.get('success'):
                self._fail(result.get('reason', 'lift_failed'))
            elif result.get('position_verified') is False:
                future = job['future']
                self._job = None
                if not future.done():
                    future.set_result(LiftResult(result['request_id'], result['operation'],
                                                 result['command_completed'], result['estimated_position'],
                                                 result['source']))
            return

    def _fail(self, reason):
        if self._job is None:
            return
        future = self._job['future']
        self._job = None
        if not future.done():
            future.set_exception(LiftError(reason))

    def _tick(self):
        if self._job is None:
            return
        if self._job['future'].cancelled():
            self._job = None
            self._send_stop()
        elif self._job['deadline'] is not None and time.monotonic() > self._job['deadline']:
            self._fail('lift_result_timeout')
            self._send_stop()
