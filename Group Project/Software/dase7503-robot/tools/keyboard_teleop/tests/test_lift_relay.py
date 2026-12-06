"""Unit checks for the v5 lift relay rules; no serial device is opened."""
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pi'))

from bridge import LiftRelay


class FakeBoard:
    def __init__(self):
        self.sent = []

    def send(self, line):
        self.sent.append(line)


def lift_state(phase, request_id, estimate='unknown', fault=0):
    return ('LIFT STATE boot=7 id=%d phase=%s target=up estimate=%s source=timed '
            'complete=%d verified=0 fault=%d pulse_us=0 duration_ms=5000 error=none'
            % (request_id, phase, estimate, int(phase == 'complete'), fault))


class LiftRelayTest(unittest.TestCase):
    def setUp(self):
        self.board = FakeBoard()
        self.relay = LiftRelay(self.board)

    def test_request_stops_wheels_then_waits_before_the_board_request(self):
        self.relay.request('UP')
        self.assertEqual(self.board.sent, ['STOP'])
        self.relay.tick(self.relay.pending[0] - .01)
        self.assertEqual(self.board.sent, ['STOP'])
        self.relay.tick(self.relay.pending[0])
        self.assertEqual(self.board.sent[0], 'STOP')
        self.assertTrue(self.board.sent[1].startswith('LIFT UP '))

    def test_request_ids_strictly_increase(self):
        ids = []
        for _ in range(3):
            self.relay.request('INIT')
            self.relay.tick(self.relay.pending[0])
            ids.append(int(self.board.sent[-1].split()[2]))
        self.assertEqual(ids, sorted(set(ids)))
        self.assertEqual(len(ids), 3)

    def test_busy_covers_pending_send_grace_and_moving(self):
        self.assertFalse(self.relay.busy(1000.))
        self.relay.request('UP')
        self.assertTrue(self.relay.busy(1000.))
        sent_at = self.relay.pending[0]
        self.relay.tick(sent_at)
        self.assertTrue(self.relay.busy(sent_at + .1))
        self.assertFalse(self.relay.busy(sent_at + .6))
        self.relay.observe(lift_state('moving', 42))
        self.assertTrue(self.relay.busy(sent_at + 100.))

    def test_stop_is_immediate_and_cancels_a_pending_action(self):
        self.relay.request('DOWN')
        self.relay.request('STOP')
        self.assertEqual(self.board.sent[-1], 'LIFT STOP')
        self.assertIsNone(self.relay.pending)

    def test_keepalive_only_while_moving_and_on_request_id(self):
        self.relay.observe(lift_state('moving', 41))
        self.assertEqual(self.relay.active_id, 41)
        now = 100.
        self.relay.tick(now)
        self.assertEqual(self.board.sent[-1], 'LIFT KEEP 41')
        count = len(self.board.sent)
        self.relay.tick(now + .1)
        self.assertEqual(len(self.board.sent), count)
        self.relay.tick(now + .3)
        self.assertEqual(len(self.board.sent), count + 1)
        self.relay.observe(lift_state('complete', 41, estimate='up'))
        self.assertEqual(self.relay.active_id, 0)
        count = len(self.board.sent)
        self.relay.tick(now + 1.)
        self.assertEqual(len(self.board.sent), count)

    def test_settle_refusal_is_retried_once_then_reported(self):
        self.relay.request('INIT')
        self.relay.tick(self.relay.pending[0])
        first = int(self.board.sent[-1].split()[2])
        self.assertFalse(self.relay.observe(
            'LIFT REFUSED id=%d reason=chassis_not_settled' % first))
        self.assertIsNotNone(self.relay.pending)
        self.relay.tick(self.relay.pending[0])
        second = int(self.board.sent[-1].split()[2])
        self.assertGreater(second, first)
        self.assertTrue(self.relay.observe(
            'LIFT REFUSED id=%d reason=chassis_not_settled' % second))

    def test_other_refusals_are_never_retried(self):
        self.relay.request('UP')
        self.relay.tick(self.relay.pending[0])
        request_id = int(self.board.sent[-1].split()[2])
        self.assertTrue(self.relay.observe(
            'LIFT REFUSED id=%d reason=initialize_low_required' % request_id))
        self.assertIsNone(self.relay.pending)


if __name__ == '__main__':
    unittest.main()
