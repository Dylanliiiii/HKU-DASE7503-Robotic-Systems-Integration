#!/usr/bin/env python3
"""Reproduce the 2026-11-25 offline drop-alignment geometry calculation.

No ROS, network, robot, or plan mutations. The observed A payload offset is
embedded from the saved diagnostic; it is a sensitivity case for B/C/D, whose
payload offsets have not been measured. Output uses the current checked-in map
and scene geometry, while each candidate overrides approach distances in RAM.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'tools/full_mission'))
from audit_geometry import Grid
from decision.cargo_scene import CargoScene, convex_hull

ACTUAL_A_OFFSET = [-0.002398177646762391, -0.027016532654225007, -0.007819358740431806]
CANDIDATES = [('all_30cm', dict.fromkeys('ABCD', .30)),
              ('C_20cm', dict(A=.30, B=.30, C=.20, D=.30)),
              ('selected_C_15cm', dict(A=.30, B=.30, C=.15, D=.30))]


def run_candidate(original, gaps, actual):
    plan=copy.deepcopy(original)
    for rack in plan['racks']:
        rack['drop_approach'][0]=round(rack['drop'][0]-gaps[rack['rack']],8)
    grid=Grid(ROOT,plan)
    scene=CargoScene(plan['scene'])
    current=[*plan['start_pose'][:2],0.]
    result=dict(segments_passed=0, issues=[], rotation={}, circle_clearance={})
    for rack in plan['racks']:
        letter=rack['rack']
        grid.scene(scene.snapshot())
        try:
            grid.path(current,rack['scan'])
            grid.straight(rack['scan'],rack['pickup'])
            result['segments_passed']+=2
        except ValueError as error:
            result['issues'].append([letter,'to_pickup',str(error)])
        scene.pickup(letter,rack['pickup'])
        if actual:
            scene.attached['relative_pose']=list(ACTUAL_A_OFFSET)
        state=scene.snapshot()
        grid.scene(state)
        grid.footprint=convex_hull([(x+dx,y+dy) for x,y in state['footprint']
                                   for dx in(-.01,.01) for dy in(-.01,.01)])
        grid.cache={}
        try:
            grid.path(rack['pickup'],rack['drop_approach'])
            grid.straight(rack['drop_approach'],rack['drop'])
            result['segments_passed']+=2
        except ValueError as error:
            result['issues'].append([letter,'carry_drop',str(error)])
        bad_center=bad_offset=0
        for offset in range(17):
            radius=0. if offset==0 else .06
            bearing=2*math.pi*(offset-1)/16
            x=rack['drop_approach'][0]+radius*math.cos(bearing)
            y=rack['drop_approach'][1]+radius*math.sin(bearing)
            for deg in range(-180,180,2):
                if not grid.free([x,y,math.radians(deg)]):
                    if offset==0:bad_center+=1
                    else:bad_offset+=1
        result['rotation'][letter]=dict(colliding_center_angles=bad_center,
                                        colliding_offset_angle_pairs=bad_offset)
        radius=max(math.hypot(x,y) for x,y in grid.footprint)
        x,y,_=rack['drop_approach']
        nearest=float('inf')
        for row in range(grid.h):
            for col in range(grid.w):
                if grid.data[row*grid.w+col]==0:continue
                xa=grid.origin[0]+col*grid.res
                ya=grid.origin[1]+row*grid.res
                distance=math.hypot(max(xa-x,0,x-xa-grid.res),
                                    max(ya-y,0,y-ya-grid.res))
                nearest=min(nearest,distance)
        result['circle_clearance'][letter]=dict(padded_payload_radius_m=radius,
            nearest_occupied_cell_distance_m=nearest,
            any_yaw_clearance_with_6cm_position_error_m=nearest-radius-.06)
        scene.drop(rack['drop'])
        grid.scene(scene.snapshot())
        try:
            grid.straight(rack['drop'],rack['exit'])
            result['segments_passed']+=1
        except ValueError as error:
            result['issues'].append([letter,'exit',str(error)])
        current=rack['exit']
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    report={name:{'nominal':run_candidate(plan,gaps,False),
                  'observed_A_offset_sensitivity':run_candidate(plan,gaps,True)}
            for name,gaps in CANDIDATES}
    text=json.dumps(report,indent=2)+'\n'
    if args.output:args.output.write_text(text)
    else:print(text,end='')


if __name__=='__main__':main()
