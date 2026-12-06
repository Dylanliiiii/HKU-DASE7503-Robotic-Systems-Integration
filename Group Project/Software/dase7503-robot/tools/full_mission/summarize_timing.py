#!/usr/bin/env python3
"""Report START-to-COMPLETE time and task-log checks; never control the robot."""
import argparse
from collections import Counter
from datetime import datetime
import json
from pathlib import Path


def summarize(events):
    problems = []
    starts = [i for i,e in enumerate(events) if e['event']=='QR_SAVED' and e.get('expected')=='START']
    finishes = [i for i,e in enumerate(events) if e['event']=='MISSION_COMPLETE']
    if len(starts)!=1 or len(finishes)!=1 or starts[0]>=finishes[0]:
        return dict(log_checks_passed=False,recorded_time_under_180s=False,
                    problems=['Expected one START read followed by one complete mission.'])
    first,last = starts[0],finishes[0]
    task = events[first:last+1]
    stamp = lambda e:datetime.fromisoformat(e['timestamp']).timestamp()
    times = [stamp(e) for e in task]
    elapsed = times[-1]-times[0]
    if any(b<a for a,b in zip(times,times[1:])):problems.append('Timestamps moved backwards.')
    final = task[-1]
    if (final.get('racks')!=4 or final.get('navigation_only') is not False or
            final.get('qr_skipped') is not False or final.get('resume_rack') is not None):
        problems.append('Not a complete four-rack carry task from START.')
    if any(e.get('rehearsal') is not False for e in task):problems.append('Not a physical-run log.')
    if any(e['event'] in ('MISSION_ABORTED','MISSION_RESUMED','QR_SKIPPED') for e in events):
        problems.append('Task was aborted, resumed, or skipped a QR.')
    qr = [e for e in task if e['event']=='QR_SAVED']
    expected = ['START','RACKA','RACKB','RACKC','RACKD','END']
    if [e.get('expected') for e in qr]!=expected:
        problems.append('QR sequence is incomplete or out of order.')
    for e in qr:
        label,raw = e.get('expected',''),e.get('raw_text','')
        valid_text = raw==label if label in ('START','END') else raw.startswith(label+'_') and len(raw)>len(label)+1
        if e.get('simulated') is not False or not valid_text or not e.get('image_stamp_ns',0)>0:
            problems.append('A QR lacks a real image-backed observation: '+label)
    lifts = [e for e in task if e['event']=='LIFT_CONFIRMED' and e.get('operation')!='INIT']
    if ([e.get('operation') for e in lifts]!=['UP','DOWN']*4 or any(
            e.get('command_completed') is not True or e.get('estimated_position')!=e['operation'].lower() for e in lifts)):
        problems.append('Four confirmed raise/lower pairs are missing.')
    arrived = Counter(e.get('leg') for e in task if e['event']=='DOCK_ARRIVED_STOPPED')
    if arrived['pickup']!=4 or arrived['drop']!=4:
        problems.append('Four pickup and drop completions are missing.')

    begin = {'NAV_START':'navigation','DOCK_BEGIN':'short_moves','LIFT_REQUEST':'lift',
             'HEADING_BEGIN':'heading','WAIT_QR':'qr'}
    end = {'NAV_ARRIVED_STOPPED':'navigation','DOCK_ARRIVED_STOPPED':'short_moves',
           'LIFT_CONFIRMED':'lift','HEADING_ARRIVED_STOPPED':'heading','QR_SAVED':'qr'}
    pending,groups,legs = {},Counter(),Counter()
    for e in task:
        kind = e['event']
        if kind in begin:
            # Repeated WAIT_QR after a search move is the same wait. Likewise
            # a navigation retry belongs to its original unfinished leg.
            pending.setdefault(begin[kind],e)
        if kind in end and end[kind] in pending:
            group = end[kind]
            start = pending.pop(group)
            duration = stamp(e)-stamp(start)
            groups[group] += duration
            legs[group+':'+str(start.get('leg',start.get('operation',start.get('expected',''))))] += duration
    unclassified = elapsed-sum(groups.values())
    if pending or unclassified < -.001:problems.append('Stage timing is incomplete or overlaps.')
    return dict(start_to_complete_s=elapsed,log_checks_passed=not problems,
                recorded_time_under_180s=not problems and elapsed<180.,target_s=180.,
                seconds_over_target=max(0.,elapsed-180.),groups_s=dict(groups),by_leg_s=dict(legs),
                other_intervals_s=unclassified,problems=problems,
                limitation='Log checks cannot confirm physical clearance, no contact, placement accuracy or repeatability.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mission_log',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--require-under-180',action='store_true')
    args=parser.parse_args()
    result=summarize([json.loads(line) for line in args.mission_log.read_text().splitlines() if line.strip()])
    rendered=json.dumps(result,ensure_ascii=False,indent=2)+'\n'
    if args.output:args.output.write_text(rendered)
    print(rendered,end='')
    return int(args.require_under_180 and not result['recorded_time_under_180s'])


if __name__=='__main__':raise SystemExit(main())
