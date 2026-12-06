#!/usr/bin/env python3
"""Reproduce whole-rack transit checks with circumscribed planner footprints."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tools/full_mission'))
from audit_geometry import Grid
from decision.cargo_scene import CargoScene, planner_footprint
ACTUAL_A_OFFSET=[-.002398177646762391,-.027016532654225007,-.007819358740431806]


def calculate(plan,exit_distance,actual_offset):
    p=copy.deepcopy(plan)
    for rack in p['racks']:rack['exit'][0]=round(rack['drop'][0]-exit_distance,12)
    grid=Grid(ROOT,p);scene=CargoScene(p['scene']);current=list(p['start_pose'])
    output=dict(exit_distance_m=exit_distance,actual_A_offset_sensitivity=actual_offset,
                segments=[],passed=True,pre_drop_clearance_bounds=[])
    def segment(name,target,straight=False,docking_rack=None):
        nonlocal current
        state=scene.snapshot();grid.scene(state,docking_rack=docking_rack,planner=not straight)
        item=dict(name=name,planner_polygon=not straight,scene_revision=scene.revision,
                  actual_radius_m=max(math.hypot(x,y) for x,y in state['footprint']),
                  passed=True,start=current,goal=target,docking_rack=docking_rack)
        try:
            if straight:item['checked_samples']=grid.straight(current,target)
            else:
                path=grid.path(current,target)
                item['checked_samples']=len(path)
                item['path_length_m']=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
        except ValueError as error:
            item['passed']=False;item['error']=str(error);output['passed']=False
        output['segments'].append(item);current=target
    segment('START_turn',[*current[:2],0.],True)
    for rack in p['racks']:
        k=rack['rack'];segment(k+'_scan',rack['scan'])
        segment(k+'_entry',rack['pickup'],True,k)
        scene.pickup(k,rack['pickup'])
        if actual_offset:scene.attached['relative_pose']=list(ACTUAL_A_OFFSET)
        segment(k+'_carry',rack['drop_approach'])
        x,y,_=rack['drop_approach'];radius=max(math.hypot(a,b) for a,b in grid.footprint)
        nearest=float('inf')
        for row in range(grid.h):
            for col in range(grid.w):
                if grid.data[row*grid.w+col]==0:continue
                xa=grid.origin[0]+col*grid.res;ya=grid.origin[1]+row*grid.res
                nearest=min(nearest,math.hypot(max(xa-x,0,x-xa-grid.res),max(ya-y,0,y-ya-grid.res)))
        output['pre_drop_clearance_bounds'].append(dict(rack=k,
            enclosing_padded_planner_radius_m=radius,nearest_occupied_cell_distance_m=nearest,
            circle_bound_m=nearest-radius,after_10cm_relative_position_error_bound_m=nearest-radius-.1))
        segment(k+'_place',rack['drop'],True)
        scene.drop(rack['drop']);segment(k+'_exit',rack['exit'],True,k)
    segment('END_approach',[*p['end'][:2],0.]);segment('END_face',p['end'],True)
    return output


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    cases=[calculate(plan,distance,observed) for distance in (.28,.30,.32) for observed in (False,True)]
    selected=[r for r in cases if r['exit_distance_m']==.32]
    assert all(r['passed'] and len(r['segments'])==23 for r in selected)
    relevant=['tools/full_mission/plan.json','tools/full_mission/generate_plan.py',
              'tools/full_mission/audit_geometry.py','ros_ws/src/decision/decision/cargo_scene.py']
    report=dict(passed=True,selection='32cm exit for all four racks; original drop and early approach poses retained',
        planner_geometry='32 vertices at R/cos(pi/32); R is farthest true body/load vertex; existing 1cm Nav2 padding applied separately',
        local_geometry='True body/load polygon; only controlled entry/exit audit exposes the selected physical rack legs',
        input_sha256={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in relevant},
        cases=cases,actual_A_offset_m_m_rad=ACTUAL_A_OFFSET,
        actual_offset_assumption='Measured A offset applied to B/C/D as sensitivity only; their real offsets remain unmeasured',
        rejected_28cm='Whole-cell checks show insufficient clearance at newly placed rack exits / transition to grid-centre paths',
        positional_uncertainty_limit='Static nominal layout is not certified for +/-10cm field/map relative error. B/C/D approach clearance bounds and exit clearances are smaller than 10cm. Negative uncertainty bounds mean no guarantee, not proof every perturbation collides.',
        limitation='Static geometry only, not Nav2/DWB/AMCL or hardware execution; no real-world success claim',
        reproduction='PYTHONDONTWRITEBYTECODE=1 python3 tools/full_mission/evidence/audit_planner_footprint_20261125.py --output /tmp/planner_footprint_check.json')
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps([dict(exit_m=r['exit_distance_m'],actual_A_offset=r['actual_A_offset_sensitivity'],passed=r['passed'],failed=[s['name'] for s in r['segments'] if not s['passed']]) for r in cases],indent=2))

if __name__=='__main__':main()
