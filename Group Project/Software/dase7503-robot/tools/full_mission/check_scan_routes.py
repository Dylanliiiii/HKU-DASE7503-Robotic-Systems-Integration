#!/usr/bin/env python3
"""Footprint and delayed-controller sensitivity checks for the scan routes.

The tested offsets are scenarios, not measured bounds on localization/slip.
Uses whole occupied map cells and the same 1 cm footprint padding as the audit.
"""
import argparse
import json
import math
from pathlib import Path
import sys
from audit_geometry import Grid,ROOT
from decision.cargo_scene import CargoScene,compose,relative_pose
from decision.docking import StraightDock,SidewaysDock
sys.path.insert(0,str(ROOT/'ros_ws/src/decision/test'))
from motion_model import simulate


def check():
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    grid=Grid(ROOT,plan);scene=CargoScene(plan['scene']);cases=[]
    motion_cases=0;search_cases=0;motion_seconds=[]
    models=[dict(acceleration=.6),dict(acceleration=.3,response_time=.16),
            dict(acceleration=.6,tracking_gain=.65,deadband=.01)]
    for rack in plan['racks'][:3]:
        grid.scene(scene.snapshot(),planner=False)
        # B retains its precise aisle stage. A/C begin at the Nav2 arrival window.
        radius=.012 if rack.get('scan_stage_required',False) else .06
        for dx,dy in ((0.,0.),(-radius,0.),(radius,0.),(0.,-radius),(0.,radius)):
            for mx in (-.03,0.,.03):
                for my in (-.03,0.,.03):
                    for yaw in (-.04,0.,.04):
                        a=[rack['scan_approach'][0]+dx+mx,rack['scan_approach'][1]+dy+my,yaw]
                        b=[rack['scan'][0]+mx,a[1],0.]
                        c=[rack['scan'][0]+mx,rack['scan'][1]+my,0.]
                        grid.straight(a,b);grid.straight(b,c)
                        cases.append(dict(rack=rack['rack'],nav_or_stage_offset=[dx,dy],
                                          map_offset=[mx,my],yaw=yaw))
        # Check the actual accelerated local controllers, their gate transitions
        # and post-stop coast. B begins with the full Nav arrival window, then
        # centres in the aisle; only after that may it traverse sideways.
        for dx,dy in ((0.,0.),(-.06,0.),(.06,0.),(0.,-.06),(0.,.06)):
            for yaw in (-.04,0.,.04):
                for plant in models:
                    start=[rack['scan_approach'][0]+dx,rack['scan_approach'][1]+dy,yaw]
                    trace=[]
                    if rack.get('scan_stage_required',False):
                        goal=relative_pose(start,rack['scan_approach'])
                        stage=simulate(StraightDock(goal,.30,.9,motion_profile='efficient'),**plant)
                        assert stage['done'],('stage',rack['rack'],start,plant)
                        trace.extend(compose(start,p) for p in stage['trace'])
                        start=compose(start,stage['pose'])
                    goal=relative_pose(start,rack['scan'])
                    result=simulate(SidewaysDock(goal,.55,.9,motion_profile='efficient'),**plant)
                    assert result['done'] and math.dist(result['pose'][:2],goal[:2])<=.012
                    assert abs(math.remainder(result['pose'][2]-goal[2],math.tau))<=.04
                    trace.extend(compose(start,p) for p in result['trace'])
                    motion_seconds.append(result['seconds'])
                    for mx in (-.03,0.,.03):
                        for my in (-.03,0.,.03):
                            assert all(grid.free([p[0]+mx,p[1]+my,p[2]]) for p in trace),(
                                'local_scan_trace',rack['rack'],dx,dy,yaw,mx,my,plant)
                            motion_cases+=1
                            scan_stop=compose(start,result['pose']);scan_stop[0]+=mx;scan_stop[1]+=my
                            # Existing rack-search envelope remains 3cm actual
                            # travel for a 2cm target, including drift margins.
                            for lateral in (-.008,.008):
                                for error in (-.04,.04):
                                    grid.straight(compose(scan_stop,[-.03,lateral,error]),
                                                  compose(scan_stop,[.03,lateral,error]))
                                    search_cases+=1
        if rack['rack']=='C':
            opposite=[rack['pickup'][0]+.525,rack['pickup'][1],math.pi]
            c_opposite=dict(pose=opposite,clear_with_padding=grid.free(opposite))
            assert not c_opposite['clear_with_padding'],'Re-evaluate the rejected C face if geometry changes'
        scene.pickup(rack['rack'],rack['pickup']);scene.drop(rack['drop'])
    rack=plan['racks'][-1]
    grid.scene(scene.snapshot(),planner=False)
    for dx in (-.09,0.,.09):
        for dy in (-.09,0.,.09):
            a=[rack['scan'][0]+dx,rack['scan'][1]+dy,0.]
            grid.straight(a,[a[0],a[1],math.pi])
    loaded_turn = 'carry_heading' in rack
    if loaded_turn:
        scene.pickup('D',rack['pickup'])
        for load_x in (-.03,0.,.03):
            for load_y in (-.03,0.,.03):
                scene.attached['relative_pose'][:2]=[load_x,load_y]
                grid.scene(scene.snapshot(),planner=False)
                for dx in (-.12,0.,.12):
                    for dy in (-.12,0.,.12):
                        a=[1.2+dx,.1+dy,math.pi]
                        grid.straight(a,[a[0],a[1],0.])
    return dict(passed=True,abc_approach_cases=len(cases),abc_cases=cases,
        abc_local_motion_cases=motion_cases,abc_search_envelope_cases=search_cases,
        models=models,local_sideways_linear_mps=.55,local_angular_radps=.9,
        local_stage_linear_mps=.30,model_scan_seconds_range=[min(motion_seconds),max(motion_seconds)],
        rejected_c_opposite_face=c_opposite,d_empty_turn_offsets_m=[-.09,0.,.09],
        loaded_turn_present=loaded_turn,
        d_loaded_turn_base_offsets_m=[-.12,0.,.12] if loaded_turn else [],
        d_loaded_relative_load_offsets_m=[-.03,0.,.03] if loaded_turn else [],
        limitation='Geometry and uncalibrated delay-model scenarios only. Offsets are not measured error bounds; no physical clearance, camera/lidar visibility or mission duration is guaranteed.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    report=check();args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='abc_cases'},indent=2))
