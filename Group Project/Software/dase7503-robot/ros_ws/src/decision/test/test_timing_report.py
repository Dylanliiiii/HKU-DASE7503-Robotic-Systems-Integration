"""The timing report must not accept skipped, resumed or incomplete fast runs."""
from datetime import datetime,timezone,timedelta
import importlib.util
from pathlib import Path
import unittest

spec=importlib.util.spec_from_file_location('summarize_timing',Path(__file__).parents[4]/'tools/full_mission/summarize_timing.py')
report=importlib.util.module_from_spec(spec)
spec.loader.exec_module(report)


def events(duration):
    result=[]
    start=datetime(2026,11,26,tzinfo=timezone.utc)
    def add(event,**fields):
        result.append(dict(event=event,timestamp=(start+timedelta(seconds=len(result))).isoformat(),rehearsal=False,**fields))
    def qr(label):
        add('QR_SAVED',expected=label,raw_text=label+'_1234' if label.startswith('RACK') else label,
            simulated=False,image_stamp_ns=1)
    qr('START')
    for rack in 'ABCD':
        add('WAIT_QR',expected='RACK'+rack)
        if rack=='C':add('WAIT_QR',expected='RACK'+rack)
        qr('RACK'+rack)
        for leg,operation in (('pickup','UP'),('drop','DOWN')):
            add('DOCK_BEGIN',leg=leg)
            add('DOCK_ARRIVED_STOPPED',leg=leg)
            add('LIFT_REQUEST',operation=operation)
            add('LIFT_CONFIRMED',operation=operation,command_completed=True,estimated_position=operation.lower())
    add('WAIT_QR',expected='END');qr('END')
    add('MISSION_COMPLETE',racks=4,navigation_only=False,qr_skipped=False,resume_rack=None)
    result[-1]['timestamp']=(start+timedelta(seconds=duration)).isoformat()
    return result


class TimingReportTests(unittest.TestCase):
    def test_complete_log_and_strict_three_minute_boundary(self):
        for seconds,passed in ((179.999,True),(180.,False),(259.,False)):
            r=report.summarize(events(seconds))
            self.assertTrue(r['log_checks_passed'])
            self.assertEqual(r['recorded_time_under_180s'],passed)

    def test_repeated_qr_wait_does_not_hide_search_time(self):
        r=report.summarize(events(179.))
        self.assertEqual(r['by_leg_s']['qr:RACKC'],2.)
        self.assertAlmostEqual(sum(r['groups_s'].values())+r['other_intervals_s'],179.)

    def test_resume_skip_simulation_missing_lift_and_missing_qr_cannot_pass(self):
        for kind in ('resume','skip','simulation','lift','qr','unfinished'):
            rows=events(100.)
            if kind=='resume':rows[-1]['resume_rack']='A'
            elif kind=='skip':rows[-1]['qr_skipped']=True
            elif kind=='simulation':rows[0]['simulated']=True
            elif kind=='lift':rows=[e for e in rows if e['event']!='LIFT_CONFIRMED']
            elif kind=='qr':rows=[e for e in rows if e.get('expected')!='RACKB']
            else:rows=rows[:-1]
            result=report.summarize(rows)
            self.assertFalse(result['recorded_time_under_180s'],kind)
            self.assertTrue(result['problems'],kind)


if __name__=='__main__':unittest.main()
