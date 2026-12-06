#!/usr/bin/env python3
"""Read-only replay of terminal scans and the old stopped pose; never moves hardware."""
import argparse
from collections import deque
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'ros_ws/src/decision'))
from decision.navigation_recovery import RetreatPlanner
from decision.cargo_scene import CargoScene
from audit_geometry import Grid


def main():
    from mcap_ros2.reader import read_ros2_messages
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    bag=args.run/'telemetry/telemetry_0.mcap'
    log=next(args.run.glob('mission*.jsonl'))
    events=[json.loads(line) for line in log.read_text().splitlines()]
    abort=next(event for event in reversed(events) if event['event']=='MISSION_ABORTED')
    scans=deque((message.ros_msg for message in read_ros2_messages(bag,topics=['/scan'])),maxlen=15)
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    rows=[]
    for scan in scans:
        planner=RetreatPlanner(scan,plan['scene']['empty_footprint'])
        rows.append(dict(stamp_ns=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec,
            minimum_raw_clearance_m=planner.clearance((0.,0.)),
            candidate_without_static_map=planner.choose(.08,lambda poly:True)))
    old_plan=json.loads((args.run/'plan.json').read_text())
    comparisons={}
    for label,p in [('recorded_plan',old_plan),('measured_plan',plan)]:
        grid=Grid(ROOT,p);grid.scene(CargoScene(p['scene']).snapshot(),planner=True)
        comparisons[label]=grid.free(abort['map_pose'])
    report=dict(source=str(args.run),bag_sha256=hashlib.sha256(bag.read_bytes()).hexdigest(),
        abort_reason=abort['reason'],recorded_pose=abort['map_pose'],
        stopped_pose_static_planner_free=comparisons,terminal_scans=rows,
        verified_raw_retreat_candidates=sum(row['candidate_without_static_map'] is not None for row in rows),
        limitation='Recorded stationary scans, raw visibility test only. No command was executed. '
                   'Self/near-body returns and occluded sectors can deny escape. Static map freedom does not prove live navigation success.')
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='terminal_scans'},indent=2))


if __name__=='__main__':main()
