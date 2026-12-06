#!/usr/bin/env python3
"""D reverse carry and open scan sweeps with occupied-cell geometry and delay.

Uses nominal and last-run observed rack layouts. Perturbations are scenarios,
not measured bounds on localization, rack placement or load slip.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
from audit_geometry import Grid,ROOT
from decision.cargo_scene import CargoScene,compose,relative_pose,reorient_loaded_base
from decision.docking import OpenSpaceDock,ForwardExit,ReverseExit
sys.path.insert(0,str(ROOT/'ros_ws/src/decision/test'))
from motion_model import simulate


def check(observed_runs=()):
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    recorded=json.loads((ROOT/'tools/full_mission/evidence/time_optimization_round4/successful_run_review.json').read_text())
    d=plan['racks'][-1];grid=Grid(ROOT,plan);counts={'carry':0,'placement_exit':0,'end_motion':0,'d_scan_motion':0,'end_qr_envelope':0}
    scenes=[]
    scene=CargoScene(plan['scene'])
    for rack in plan['racks'][:3]:scene.pickup(rack['rack'],rack['pickup']);scene.drop(rack['drop'])
    scenes.append(('nominal',scene))
    scene=CargoScene(plan['scene']);observed=recorded['scene_before_d_scan']
    scene.standing=observed['standing'];scene.moved=set(observed['moved']);scene.rack_geometries=observed['rack_geometries']
    scenes.append(('recorded',scene))
    attachments=[[.003,-.007,-.025],[.01,0.,0.],[.017,.007,.025],recorded['d_attachment']]
    for path in observed_runs:
        review=json.loads(path.read_text());observed=review['scene_before_d_scan']
        scene=CargoScene(plan['scene'])
        scene.standing=observed['standing'];scene.moved=set(observed['moved']);scene.rack_geometries=observed['rack_geometries']
        scenes.append((review['run'],scene))
        attachments.append(review['d_attachment'])
    models=[dict(acceleration=.6),dict(acceleration=.3,response_time=.16),
            dict(acceleration=.6,tracking_gain=.65,deadband=.01)]
    exit_models=[]
    for plant in models:
        forward=simulate(ForwardExit((0.,0.,0.),motion_profile='efficient'),**plant)
        original=simulate(ReverseExit((0.,0.,0.),motion_profile='efficient'),**plant)
        assert forward['done'] and forward['pose'][0]>=.352
        assert abs(forward['pose'][0]+original['pose'][0])<1e-12
        exit_models.append(forward)
    timings=[]
    for label,scene in scenes:
        grid.scene(scene.snapshot(),planner=False)
        for dx,dy in ((0.,0.),(-.09,0.),(.09,0.),(0.,-.09),(0.,.09)):
            for yaw in (-.04,.04):
                start=[d['scan_approach'][0]+dx,d['scan_approach'][1]+dy,yaw]
                target=relative_pose(start,d['scan'])
                for plant in models:
                    result=simulate(OpenSpaceDock(target,.30,1.6,motion_profile='efficient'),**plant)
                    assert result['done'] and math.dist(result['pose'][:2],target[:2])<=.012
                    assert abs(math.remainder(result['pose'][2]-target[2],math.tau))<=.04
                    assert all(grid.free(compose(start,p)) for p in result['trace']),('D scan',label,start)
                    counts['d_scan_motion']+=1
        for attachment in attachments:
            loaded=copy.deepcopy(scene);loaded.standing.pop('D');loaded.moved.add('D')
            loaded.attached={'rack':'D','relative_pose':attachment}
            drop=reorient_loaded_base(d['drop'],math.pi,attachment)
            approach=reorient_loaded_base(d['drop_approach'],math.pi,attachment)
            old_centre=compose(d['drop'],attachment)
            assert math.dist(old_centre[:2],compose(drop,attachment)[:2])<1e-10
            grid.scene(loaded.snapshot(),planner=True)
            pickup=compose(d['pickup'],[-attachment[0],-attachment[1],0.])
            center=[*plan['transit_center'][:2],math.pi]
            grid.path(pickup,center);grid.path(center,approach);counts['carry']+=2
            for mx in (-.03,0.,.03):
                for my in (-.03,0.,.03):
                    # Loaded final staging may end up 6cm short/long; the
                    # straight controller aligns laterally before backing in.
                    shifted=lambda p:[p[0]+mx,p[1]+my,p[2]]
                    placed=shifted(drop)
                    grid.scene(loaded.snapshot(),planner=False)
                    for dx in (-.06,0.,.06):
                        start=shifted(approach);start[0]+=dx
                        grid.straight(start,placed)
                    empty=copy.deepcopy(loaded);empty.drop(placed)
                    grid.scene(empty.snapshot(),planner=False,docking_rack='D')
                    counts['placement_exit']+=1
                    for plant,exit_result in zip(models,exit_models):
                        # Include the same post-arrival coasting already present
                        # in ReverseExit, instead of assuming an exact 36cm stop.
                        grid.scene(empty.snapshot(),planner=False,docking_rack='D')
                        assert all(grid.free(compose(placed,p)) for p in exit_result['trace'])
                        exit_pose=compose(placed,exit_result['pose'])
                        grid.scene(empty.snapshot(),planner=False)
                        target=relative_pose(exit_pose,shifted(plan['end']))
                        result=simulate(OpenSpaceDock(target,.30,1.4,motion_profile='efficient'),**plant)
                        assert result['done'] and math.dist(result['pose'][:2],target[:2])<=.012
                        assert abs(math.remainder(result['pose'][2]-target[2],math.tau))<=.04
                        assert all(grid.free(compose(exit_pose,p)) for p in result['trace']),('END',label,attachment,mx,my)
                        counts['end_motion']+=1
                        timings.append(result['seconds'])
                        # Check the entire END search guard envelope, including
                        # longitudinal coast margin and sideways/yaw drift. Use
                        # the model's actual stopped pose, not an exact goal.
                        scan_stop=compose(exit_pose,result['pose'])
                        envelope=max(abs(x) for x in plan['end_qr_search']['offsets_m'])+.01
                        for lateral in (-.008,.008):
                            for yaw in (-.04,.04):
                                grid.straight(compose(scan_stop,[-envelope,lateral,yaw]),
                                              compose(scan_stop,[envelope,lateral,yaw]))
                                counts['end_qr_envelope']+=1
    return dict(passed=True,counts=counts,models=models,scene_sources=[name for name,_ in scenes],
                local_empty_linear_mps=.30,d_scan_angular_radps=1.6,end_scan_angular_radps=1.4,
                end_search_offsets_m=plan['end_qr_search']['offsets_m'],
                end_search_guard_envelope_m=envelope,
                map_offsets_m=[-.03,0.,.03],nav_longitudinal_offsets_m=[-.06,0.,.06],
                end_model_seconds_range=[min(timings),max(timings)],loaded_turn_removed=True,
                exit_model_coasted_distances_m=[r['pose'][0] for r in exit_models],
                limitation='Model scenarios only; not physical clearance/error guarantees or a sub-180-second result.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--observed-run',type=Path,action='append',default=[],help='Additional saved field scene review')
    args=parser.parse_args();report=check(args.observed_run);args.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
