"""Adaptive approach evidence and START sequencing, without ROS or Gazebo.

All generated audit files live in temporary directories. Run with:
python -B -m unittest -v test_adaptive_evidence
"""
import ast
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from analyze_speed import analyze
from analyze_trial import summarize
from scan_policy import START_MARKER, START_SCAN
from test_evidence_audit import TrialEvidence


def adaptive_evidence(strategies=None):
    strategies = strategies or {'A': 'direct', 'C': 'direct'}
    evidence = TrialEvidence()
    choices = {}
    evidence.events[0]['implementation'] = 'front_qr_adaptive_v2'
    for rack in 'AC':
        selected = strategies.get(rack, 'direct')
        t = evidence.find('NAVIGATE_TO_RACK', rack)['simulation_seconds']
        choices[rack] = evidence.event(
            'APPROACH_CHOICE', t + .05, rack=rack, selected=selected,
            estimated_seconds={'direct': 3. if selected == 'direct' else 8., 'reverse': 5.},
            candidate_lengths_m={'direct': .9 if selected == 'direct' else 2.4, 'reverse': .39})
        if selected == 'direct':
            begin = evidence.find('SCAN_TRANSIT_BEGIN', rack)['simulation_seconds']
            end = evidence.find('SCAN_TRANSIT_END', rack)['simulation_seconds']
            evidence.events[:] = [e for e in evidence.events if not
                                  (e.get('rack') == rack and e['state'] in
                                   ('SCAN_TRANSIT_BEGIN', 'SCAN_TRANSIT_END'))]
            evidence.poses[:] = [p for p in evidence.poses if not begin <= p['t'] <= end]
            evidence.commands[:] = [c for c in evidence.commands if not begin <= c['t'] <= end]
    return evidence, choices


class AdaptiveEvidenceTests(unittest.TestCase):
    def evaluate(self, evidence):
        with tempfile.TemporaryDirectory(prefix='dase7503_adaptive_') as temporary:
            folder = Path(temporary)
            evidence.write(folder)
            summary = summarize(folder)
            speed = analyze(folder)
        return summary, speed

    def test_direct_approaches_pass_without_reverse_transit_events(self):
        evidence, _ = adaptive_evidence()
        self.assertFalse(any(e['state'].startswith('SCAN_TRANSIT_') for e in evidence.events))
        summary, speed = self.evaluate(evidence)
        self.assertTrue(summary['passed'])
        self.assertTrue(speed['passed'])
        self.assertTrue(speed['approach_strategy_passed'])
        self.assertTrue(speed['scans_passed'])
        self.assertTrue(speed['forward_docking_passed'])
        self.assertEqual(len(speed['scans']), 5)
        self.assertEqual({v['strategy'] for v in speed['approach_strategy'].values()}, {'direct'})

    def test_faster_reverse_candidate_with_matching_transit_passes(self):
        evidence, _ = adaptive_evidence({'A': 'reverse', 'C': 'reverse'})
        summary, speed = self.evaluate(evidence)
        self.assertTrue(summary['passed'])
        self.assertTrue(speed['passed'])
        self.assertEqual({v['strategy'] for v in speed['approach_strategy'].values()}, {'reverse'})

    def test_adaptive_version_requires_choice_evidence_for_each_rack(self):
        for missing in 'AC':
            with self.subTest(missing=missing):
                evidence, _ = adaptive_evidence({'A': 'reverse', 'C': 'reverse'})
                evidence.events[:] = [e for e in evidence.events if not
                                      (e['state'] == 'APPROACH_CHOICE' and e.get('rack') == missing)]
                summary, speed = self.evaluate(evidence)
                self.assertTrue(summary['passed'])
                self.assertFalse(speed['approach_strategy_passed'])
                self.assertFalse(speed['passed'])

    def test_legacy_reverse_baseline_remains_compatible_without_choice_events(self):
        evidence = TrialEvidence()
        evidence.events[0].pop('implementation', None)
        summary, speed = self.evaluate(evidence)
        self.assertTrue(summary['passed'])
        self.assertTrue(speed['approach_strategy_passed'])
        self.assertTrue(speed['passed'])

    def test_selecting_slower_candidate_is_rejected_in_both_directions(self):
        for selected, costs in (
                ('direct', {'direct': 8., 'reverse': 5.}),
                ('reverse', {'direct': 3., 'reverse': 5.})):
            with self.subTest(selected=selected):
                evidence, choices = adaptive_evidence({'A': selected, 'C': 'direct'})
                choices['A']['estimated_seconds'] = costs
                summary, speed = self.evaluate(evidence)
                self.assertTrue(summary['passed'])
                self.assertTrue(speed['scans_passed'])
                self.assertFalse(speed['approach_strategy_passed'])
                self.assertFalse(speed['passed'])

    def test_near_tie_prefers_direct_and_rejects_reverse_choice(self):
        for selected in ('direct', 'reverse'):
            with self.subTest(selected=selected):
                evidence, choices = adaptive_evidence({'A': selected, 'C': 'direct'})
                choices['A']['estimated_seconds'] = {'direct': 5.2, 'reverse': 5.}
                summary, speed = self.evaluate(evidence)
                self.assertTrue(summary['passed'])
                self.assertEqual(speed['approach_strategy_passed'], selected == 'direct')
                self.assertEqual(speed['passed'], selected == 'direct')

    def test_direct_label_with_any_reverse_transit_event_is_rejected(self):
        for states in (('SCAN_TRANSIT_BEGIN',), ('SCAN_TRANSIT_END',),
                       ('SCAN_TRANSIT_BEGIN', 'SCAN_TRANSIT_END')):
            with self.subTest(states=states):
                evidence, _ = adaptive_evidence()
                t = evidence.find('NAVIGATE_TO_RACK', 'A')['simulation_seconds']
                for state in states:
                    evidence.event(state, t + (.1 if state.endswith('BEGIN') else 3.3), rack='A')
                summary, speed = self.evaluate(evidence)
                self.assertTrue(summary['passed'])
                self.assertFalse(speed['approach_strategy_passed'])
                self.assertFalse(speed['passed'])

    def test_direct_route_still_requires_front_face_scan(self):
        evidence, _ = adaptive_evidence()
        for row in evidence.scan_rows['RACKA_SIMULATION']:
            row['robot'][3] = 0.  # Camera points away from the front-facing card.
        summary, speed = self.evaluate(evidence)
        self.assertTrue(summary['passed'])
        self.assertFalse(speed['scans']['RACKA_SIMULATION']['front_face_visible'])
        self.assertFalse(speed['scans_passed'])
        self.assertFalse(speed['passed'])

    def test_direct_route_does_not_bypass_timestamped_contact_audit(self):
        evidence, _ = adaptive_evidence()
        t = evidence.find('LIFTED', 'A')['simulation_seconds'] + .025
        evidence.floor_contact(t, 'A')
        summary, speed = self.evaluate(evidence)
        self.assertTrue(summary['transport_clearance_passed'])
        self.assertEqual(summary['unexpected_contact_pairs'], {})
        self.assertTrue(summary['timestamped_unexpected_contacts'])
        self.assertFalse(summary['passed'])
        self.assertFalse(speed['passed'])

    def test_prestart_moves_toward_start_with_its_spawn_heading(self):
        from photo_policy import CONFIG, angle
        import math
        source = Path(__file__).with_name('sim_rack_mission.py')
        tree = ast.parse(source.read_text())
        mission = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Mission')
        method = next(n for n in mission.body if isinstance(n, ast.FunctionDef) and n.name == 'prestart')
        scope = {'CONFIG': CONFIG, 'math': math, 'angle': angle}
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), scope)
        calls=[]
        marker = CONFIG['start']['position']
        heading = math.atan2(marker[1]-1., marker[0]-2.7)
        fake=SimpleNamespace(models={'mycar':(1,2.7,1.,.03,heading)},
            event=lambda state,**details:calls.append(('event',state)),
            simulated_marker_align=lambda *args,**kwargs:calls.append(('align',args)),
            scan=lambda *args:calls.append(('scan',args)))
        scope['prestart'](fake)
        self.assertEqual([c[0] for c in calls],['event','event','align','scan'])
        target = calls[2][1]
        self.assertAlmostEqual(target[0], 2.7+.05*math.cos(heading))
        self.assertAlmostEqual(target[1], 1.+.05*math.sin(heading))
        self.assertAlmostEqual(target[2], heading)
        self.assertEqual(calls[3][1][0],'START')


if __name__ == '__main__':
    unittest.main()
