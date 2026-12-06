"""Regression evidence for offline audits; no ROS, Gazebo or live run is used.

All generated logs and analyzer output stay inside a TemporaryDirectory.
Run with: python -B -m unittest -v test_evidence_audit
"""
import json
import math
from pathlib import Path
import tempfile
import unittest

from analyze_speed import analyze
from analyze_trial import summarize
from scan_policy import START_MARKER, START_SCAN


RACKS = {'D': (1.928,0.395), 'B': (1.834,1.375),
         'A': (1.122,0.535), 'C': (1.328,1.685)}
DROPS = {'D': (.25, 1.40), 'B': (.25, .60),
         'A': (.60, 1.40), 'C': (.60, .60)}


class TrialEvidence:
    """Small, passing log contract with four deliveries and five stopped scans."""

    def __init__(self, order='ABCD'):
        self.events = []
        self.poses = []
        self.commands = []
        self.contacts = []
        self.scan_rows = {}
        self.scan_commands = {}
        self.event('PRESTART_BEGIN', 0)
        self.scan('START', 1, START_SCAN, START_MARKER, .08)
        for index, rack in enumerate(order):
            t = 12 + 20 * index
            x, y = RACKS[rack]
            drop_x, drop_y = DROPS[rack]
            self.event('NAVIGATE_TO_RACK', t, rack=rack)
            if rack in 'AC':
                self.event('SCAN_TRANSIT_BEGIN', t + .1, rack=rack)
                self.event('SCAN_TRANSIT_END', t + 3.3, rack=rack)
                for dt, dx in ((.1, -.32), (1.7, 0), (3.3, .32)):
                    self.pose(t + dt, x + dx, y)
                self.commands.append(dict(t=t + 1.7, vx=-.20, vy=0, wz=0))
            self.scan('RACK' + rack + '_SIMULATION', t + 3.5,
                      (x + .32, y), (x + .079, y), .06)
            self.event('DOCK_BEGIN', t + 4.2, rack=rack)
            self.event('DOCK_END', t + 5.8, rack=rack)
            for dt, dx in ((4.2, .32), (5, .16), (5.8, 0)):
                self.pose(t + dt, x + dx, y)
            self.event('LIFTED', t + 6, rack=rack)
            self.event('TRANSPORT_BEGIN', t + 6.05, rack=rack)
            self.event('ARRIVED', t + 13.8,
                       world_goal=[drop_x + .03, drop_y, math.pi])
            self.event('LOWERING', t + 14, rack=rack)
            self.event('DROPPED', t + 15, rack=rack)
            self.event('DELIVERED', t + 16, rack=rack)
            for dt in (6, 6.05, 6.15):
                self.pose(t + dt, x, y, cargo=rack)
            self.pose(t + 10, (x + drop_x) / 2, (y + drop_y) / 2, cargo=rack)
            self.pose(t + 14, drop_x, drop_y, cargo=rack)
            # Ordinary rack-floor contacts outside the carried interval are legal.
            self.floor_contact(t + 5.9, rack)
            self.floor_contact(t + 15.1, rack)
        self.event('MISSION_COMPLETE', 90)
        self.audit = {
            'events': self.events,
            'contact_messages': {name: 200 for name in
                                 ('field', 'rack_A', 'rack_B', 'rack_C', 'rack_D')},
            # Model the old recorder's empty, possibly delayed classification.
            'unexpected_contact_pairs': {},
            'carried_wall_bounds_violations': 0,
            'final_poses': {'rack_' + r: [*DROPS[r], 0, math.pi, 0] for r in 'ABCD'},
            'distance_m': 10,
            'rotation_rad': 0,
            'distance_by_phase_m': {'prestart': .2},
            'rotation_by_phase_rad': {r + '_approach': 0 for r in 'ABCD'},
        }

    def event(self, state, t, **details):
        item = dict(state=state, simulation_seconds=t, wall_time=1000 + 2 * t,
                    **details)
        self.events.append(item)
        return item

    def find(self, state, rack):
        return next(e for e in self.events
                    if e['state'] == state and e.get('rack') == rack)

    def pose(self, t, x, y, yaw=math.pi, cargo=None):
        racks = {'rack_' + r: [*p, 0, math.pi, 0] for r, p in RACKS.items()}
        if cargo:
            racks['rack_' + cargo] = [x, y, .045, math.pi, .045]
        item = dict(t=t, robot=[x, y, 0, yaw, 0], racks=racks)
        self.poses.append(item)
        return item

    def scan(self, value, t, body, marker, width):
        self.event('SCAN_BEGIN', t, value=value)
        self.event('SIMULATED_QR_DECODED', t + .5,
                   value=value, marker=marker, width=width)
        self.scan_rows[value] = [self.pose(t + dt, *body) for dt in (0, .25, .5)]
        commands = [dict(t=t + dt, vx=0, vy=0, wz=0) for dt in (0, .25, .5)]
        self.scan_commands[value] = commands
        self.commands.extend(commands)

    def floor_contact(self, t, rack):
        self.contacts.append(dict(t=t, a='rack_' + rack + '::body::collision_ws_foot',
                                  b='field::body::collision_floor', depth=.001))

    def write(self, folder):
        self.events.sort(key=lambda e: e['simulation_seconds'])
        (folder / 'audit.json').write_text(json.dumps(self.audit), encoding='utf-8')
        for name, rows in (('trajectory', self.poses), ('commands', self.commands),
                           ('contacts', self.contacts)):
            text = ''.join(json.dumps(row) + '\n' for row in sorted(rows, key=lambda r: r['t']))
            (folder / (name + '.jsonl')).write_text(text, encoding='utf-8')


class EvidenceAuditTests(unittest.TestCase):
    def evaluate(self, evidence):
        with tempfile.TemporaryDirectory(prefix='dase7503_evidence_') as temporary:
            folder = Path(temporary)
            evidence.write(folder)
            summary = summarize(folder)
            speed = analyze(folder)
        return summary, speed

    def test_valid_five_stopped_scans_and_four_direct_deliveries_pass(self):
        summary, speed = self.evaluate(TrialEvidence())
        self.assertTrue(summary['passed'])
        self.assertTrue(speed['passed'])
        self.assertEqual(len(speed['scans']), 5)
        self.assertTrue(speed['approach_strategy_passed'])
        self.assertTrue(speed['forward_docking_passed'])
        self.assertTrue(speed['direct_transport_passed'])
        self.assertEqual(summary['elapsed_sim_s'], 88.5)
        self.assertEqual(summary['prestart_sim_s'], 1.5)

    def test_old_delivery_order_fails_the_teacher_rule(self):
        summary, _ = self.evaluate(TrialEvidence('DABC'))
        self.assertTrue(summary['all_four_delivered'])
        self.assertTrue(summary['no_unexpected_contact_observed'])
        self.assertEqual(summary['pickup_order'], list('DABC'))
        self.assertFalse(summary['rack_order_passed'])
        self.assertFalse(summary['passed'])

    def test_scan_rotation_is_rejected_even_with_zero_translation_and_commands(self):
        evidence = TrialEvidence()
        value = 'RACKD_SIMULATION'
        for row, offset in zip(evidence.scan_rows[value], (-.09, 0, .09)):
            row['robot'][3] = math.pi + offset
        evidence.audit['rotation_rad'] = .18
        evidence.audit['rotation_by_phase_rad']['D_approach'] = .18
        summary, speed = self.evaluate(evidence)
        scan = speed['scans'][value]
        self.assertTrue(summary['passed'])
        self.assertTrue(scan['front_face_visible'])
        self.assertEqual(scan['max_displacement_m'], 0)
        self.assertAlmostEqual(scan['rotation_rad'], .18)
        self.assertFalse(speed['scans_passed'])
        self.assertFalse(speed['passed'])

    def test_nonzero_scan_commands_are_rejected_even_with_stationary_poses(self):
        for channel, value in (('vx', .05), ('wz', .36)):
            with self.subTest(channel=channel):
                evidence = TrialEvidence()
                evidence.scan_commands['RACKD_SIMULATION'][1][channel] = value
                summary, speed = self.evaluate(evidence)
                self.assertTrue(summary['passed'])
                self.assertEqual(speed['scans']['RACKD_SIMULATION']['rotation_rad'], 0)
                self.assertFalse(speed['scans_passed'])
                self.assertFalse(speed['passed'])

    def test_retreat_between_lift_and_transport_is_rejected_for_D_and_B(self):
        for rack in 'DB':
            with self.subTest(rack=rack):
                evidence = TrialEvidence()
                lifted = evidence.find('LIFTED', rack)['simulation_seconds']
                evidence.find('TRANSPORT_BEGIN', rack)['simulation_seconds'] = lifted + 1.9
                x, y = RACKS[rack]
                evidence.pose(lifted + .9, x + .15, y, cargo=rack)
                evidence.pose(lifted + 1.8, x + .30, y, cargo=rack)
                summary, speed = self.evaluate(evidence)
                direct = speed['direct_transport'][rack]
                self.assertTrue(summary['passed'])
                self.assertTrue(speed['scans_passed'])
                self.assertEqual(direct['nav_goal_count'], 1)
                self.assertAlmostEqual(direct['movement_before_transport_m'], .30)
                self.assertAlmostEqual(direct['largest_eastward_excursion_m'], .30)
                self.assertFalse(speed['direct_transport_passed'])
                self.assertFalse(speed['passed'])

    def test_retreat_after_transport_begin_is_also_rejected(self):
        evidence = TrialEvidence()
        t = evidence.find('TRANSPORT_BEGIN', 'D')['simulation_seconds']
        x, y = RACKS['D']
        evidence.pose(t + 1, x + .12, y, cargo='D')
        summary, speed = self.evaluate(evidence)
        direct = speed['direct_transport']['D']
        self.assertTrue(summary['passed'])
        self.assertEqual(direct['nav_goal_count'], 1)
        self.assertLess(direct['lift_to_transport_delay'], .2)
        self.assertLess(direct['movement_before_transport_m'], .02)
        self.assertAlmostEqual(direct['largest_eastward_excursion_m'], .12)
        self.assertFalse(speed['direct_transport_passed'])

    def test_brief_floor_contact_between_pose_samples_is_reclassified_by_timestamp(self):
        # Cover both the polling gap just after LIFTED and the transport interval.
        for after_lift in (.025, 4.025):
            with self.subTest(after_lift=after_lift):
                evidence = TrialEvidence()
                t = evidence.find('LIFTED', 'D')['simulation_seconds'] + after_lift
                self.assertTrue(all(abs(row['t'] - t) > 1e-6 for row in evidence.poses))
                evidence.floor_contact(t, 'D')
                summary, speed = self.evaluate(evidence)
                self.assertTrue(summary['all_four_delivered'])
                self.assertTrue(summary['transport_clearance_passed'])
                self.assertEqual(summary['unexpected_contact_pairs'], {})
                contacts = list(summary['timestamped_unexpected_contacts'].values())
                self.assertEqual(len(contacts), 1)
                self.assertEqual(contacts[0]['category'], 'cargo_floor')
                self.assertEqual(contacts[0]['samples'], 1)
                self.assertAlmostEqual(contacts[0]['first_t'], t)
                self.assertFalse(summary['no_unexpected_contact_observed'])
                self.assertFalse(summary['passed'])
                self.assertFalse(speed['passed'])

    def test_normal_floor_support_before_lift_and_during_lowering_stays_allowed(self):
        evidence = TrialEvidence()
        lowering = evidence.find('LOWERING', 'D')['simulation_seconds']
        lifting = evidence.find('LIFTED', 'D')['simulation_seconds']
        evidence.floor_contact(lowering, 'D')
        evidence.floor_contact(lifting + .025, 'B')  # Uncarried rack on its own feet.
        summary, speed = self.evaluate(evidence)
        self.assertTrue(summary['passed'])
        self.assertEqual(summary['timestamped_unexpected_contacts'], {})
        self.assertGreater(summary['raw_contacts_checked'], 0)
        self.assertTrue(speed['passed'])


if __name__ == '__main__':
    unittest.main()
