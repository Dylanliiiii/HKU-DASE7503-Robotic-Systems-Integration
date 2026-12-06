#!/usr/bin/env python3
"""Replay the failed loaded recovery; no ROS runtime or hardware commands."""
import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'ros_ws/src/decision'))
from decision.navigation_recovery import RetreatPlanner, inside
from decision.cargo_scan import carried_leg_point


def main():
    from mcap_ros2.reader import read_ros2_messages
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--fixture',type=Path)
    args=parser.parse_args()
    bag=args.run/'telemetry/telemetry_0.mcap'
    events=[json.loads(line) for line in next(args.run.glob('mission*.jsonl')).read_text().splitlines()]
    seconds=lambda e:datetime.fromisoformat(e['timestamp']).timestamp()
    begin=next(e for e in reversed(events) if e['event']=='NAV_RECOVERY_BEGIN')
    abort=next(e for e in reversed(events) if e['event']=='MISSION_ABORTED')
    scene=next(e for e in reversed(events) if e['event']=='CARGO_SCENE' and seconds(e)<seconds(begin))
    rows=[]; frames=[]
    for record in read_ros2_messages(bag,topics=['/scan']):
        scan=record.ros_msg
        stamp=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
        end=stamp/1e9+(len(scan.ranges)-1)*scan.time_increment
        if not seconds(begin)<=end<=seconds(abort):continue
        old=RetreatPlanner(scan,scene['footprint'])
        new=RetreatPlanner(scan,scene['footprint'],cargo_state=scene)
        self_blockers=[p for p in old.points if inside(p,old.polygon((0.,0.))) and carried_leg_point(p,scene)]
        old_delta=old.choose(.08,lambda poly:True)
        new_delta=new.choose(.08,lambda poly:True)
        assert self_blockers and all(p not in new.points for p in self_blockers)
        rows.append(dict(scan_stamp_ns=stamp,previous_self_blockers=len(self_blockers),
            previous_choice=old_delta,new_choice=new_delta,diagnostic=new.diagnostic()))
        frames.append(dict(scan_stamp_ns=stamp,angle_min=scan.angle_min,angle_increment=scan.angle_increment,
            range_min=scan.range_min,range_max=scan.range_max,
            ranges=[r if math.isfinite(r) else None for r in scan.ranges]))
    assert rows, 'No recovery scans recorded'
    report=dict(run=args.run.name,bag_sha256=hashlib.sha256(bag.read_bytes()).hexdigest(),
        original_reason=abort['reason'],frames=rows,
        self_endpoint_conflict_removed_in_all_frames=True,
        authorized_retreat_frames=sum(r['new_choice'] is not None for r in rows),
        limitation='Offline endpoint/visibility replay without a static-map veto. This is not NavFn execution '
                   'or proof of a safe real retreat. Self-mask matches remain occluded in visibility checks; '
                   'unknown space and external boundary returns can still reject movement. '
                   'The original exact selected scan stamp was not logged.')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    if args.fixture:
        args.fixture.parent.mkdir(parents=True,exist_ok=True)
        args.fixture.write_text(json.dumps(dict(run=args.run.name,bag_sha256=report['bag_sha256'],
            scene=scene,frames=frames),separators=(',',':'))+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='frames'},indent=2))


if __name__=='__main__':main()
