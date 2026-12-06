"""Exercise callback order and result correlation without requiring a ROS installation."""
from concurrent.futures import Future
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from dase7503_chassis_bridge.lift_client import LiftClient, LiftError


class FakeService:
    def __init__(self):
        self.calls = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        future = Future()
        self.calls.append(future)
        return future


class FakeNode:
    def create_client(self, *args):
        return FakeService()

    def create_subscription(self, *args):
        pass

    def create_timer(self, *args):
        pass


class ClientTests(unittest.TestCase):
    def setUp(self):
        modules = {'rclpy.task': SimpleNamespace(Future=Future),
                   'std_msgs.msg': SimpleNamespace(String=object),
                   'std_srvs.srv': SimpleNamespace(Trigger=SimpleNamespace(Request=object))}
        with patch.dict('sys.modules', modules):
            self.client = LiftClient(FakeNode())
        self.ticket = dict(session_id='connection-a', boot_id=42, request_id=2, operation='UP')

    def accept(self):
        self.client._clients[self.ticket['operation']].calls[-1].set_result(
            SimpleNamespace(success=True, message=json.dumps(self.ticket)))

    def state(self, results=None, **changes):
        data = dict(session_id='connection-a', fresh=True, position_verified=False,
                    board={'boot': 42}, results=results or [])
        data.update(changes)
        self.client._on_state(SimpleNamespace(data=json.dumps(data)))

    def result(self, **changes):
        data = dict(**self.ticket, success=True, command_completed=True,
                    estimated_position='up', position_verified=False, source='timed')
        data.update(changes)
        return data

    def test_acceptance_is_not_completion(self):
        future = self.client.raise_platform()
        self.accept()
        self.state()
        self.assertFalse(future.done())
        self.state([self.result()])
        self.assertEqual(future.result().estimated_position, 'up')
        self.assertTrue(future.result().command_completed)
        self.assertFalse(future.result().position_verified)

    def test_completion_topic_can_arrive_before_service_reply(self):
        future = self.client.raise_platform()
        self.state([self.result()])
        self.assertFalse(future.done())
        self.accept()
        self.assertTrue(future.result().command_completed)

    def test_old_result_ignored_and_matching_failure_propagated(self):
        future = self.client.raise_platform()
        self.accept()
        self.state([self.result(request_id=1)])
        self.assertFalse(future.done())
        self.state([self.result(success=False, reason='host_timeout')])
        with self.assertRaisesRegex(LiftError, 'host_timeout'):
            future.result()

    def test_disconnect_or_restart_cannot_use_cached_success(self):
        for changes in ({'fresh': False}, {'session_id': 'connection-b'}, {'board': {'boot': 43}}):
            future = self.client.raise_platform()
            self.accept()
            self.state([self.result()], **changes)
            with self.assertRaises(LiftError):
                future.result()
        self.assertEqual(len(self.client._chassis_stop.calls), 3)
        self.assertEqual(self.client._clients['STOP'].calls, [])

    def test_manual_init_reports_assumption_without_output_completion(self):
        self.ticket.update(request_id=1, operation='INIT')
        future = self.client.begin_task()
        self.accept()
        self.state([self.result(command_completed=False, estimated_position='down', source='manual')])
        self.assertFalse(future.result().command_completed)
        self.assertEqual(future.result().source, 'manual')

    def test_reset_waits_for_matching_board_result_and_does_not_claim_a_position(self):
        self.ticket.update(request_id=3,operation='RESET')
        future=self.client.reset_fault();self.accept()
        self.assertFalse(future.done())
        self.state([self.result(command_completed=False,estimated_position='unknown',source='unknown')])
        self.assertEqual(future.result().operation,'RESET')
        self.assertFalse(future.result().command_completed)
        self.assertEqual(future.result().estimated_position,'unknown')

    def test_cancel_and_timeout_send_stop_without_repeat(self):
        future = self.client.raise_platform()
        future.cancel()
        self.client._tick()
        self.assertEqual(len(self.client._chassis_stop.calls), 1)
        future = self.client.raise_platform()
        self.client._job['deadline'] = 0
        self.client._tick()
        with self.assertRaisesRegex(LiftError, 'timeout'):
            future.result()
        self.assertEqual(len(self.client._chassis_stop.calls), 2)
        self.assertEqual(self.client._clients['STOP'].calls, [])
        self.assertEqual(len(self.client._clients['UP'].calls), 2)

    def test_explicit_stop_uses_lift_release_service(self):
        future = self.client.raise_platform()
        self.client.stop()
        with self.assertRaisesRegex(LiftError, 'cancelled'):
            future.result()
        self.assertEqual(len(self.client._clients['STOP'].calls), 1)
        self.assertEqual(self.client._chassis_stop.calls, [])

    def test_service_rejection_and_concurrent_call(self):
        future = self.client.lower_platform()
        second = self.client.raise_platform()
        with self.assertRaisesRegex(LiftError, 'pending'):
            second.result()
        self.client._clients['DOWN'].calls[-1].set_result(
            SimpleNamespace(success=False, message='stop_chassis_before_lift'))
        with self.assertRaisesRegex(LiftError, 'stop_chassis'):
            future.result()


if __name__ == '__main__':
    unittest.main()
