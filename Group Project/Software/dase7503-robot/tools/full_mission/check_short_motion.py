#!/usr/bin/env python3
"""Offline controller comparison on recorded start geometry, not a race-time forecast."""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'ros_ws/src/decision'),str(ROOT/'ros_ws/src/decision/test')]
from motion_model import simulate,recorded_controller
from decision.docking import StraightDock


def compare():
    fixture=json.loads((ROOT/'ros_ws/src/decision/test/data/timing_starts_20261126.json').read_text())
    scenarios=[]
    for label,plant in [('nominal',{}),('slower_response',{'acceleration':.6,'response_time':.16}),
                        ('weak_tracking',{'tracking_gain':.65,'deadband':.01})]:
        profiles={}
        for profile in ('baseline','efficient'):
            runs=[]
            for case in fixture['cases']:
                control=recorded_controller(case,profile)
                result=simulate(control,**plant)
                target=(-.36,0.,0.) if case['leg']=='exit' else case['target']
                runs.append(dict(rack=case['rack'],leg=case['leg'],done=result['done'],
                    simulated_s=result['seconds'],final_position_error_m=math.dist(result['pose'][:2],target[:2]),
                    final_yaw_error_rad=abs(math.remainder(result['pose'][2]-target[2],math.tau)),
                    **control.response.summary()))
            profiles[profile]=dict(runs=runs,all_completed=all(r['done'] for r in runs),
                total_simulated_s=sum(r['simulated_s'] for r in runs) if all(r['done'] for r in runs) else None,
                suppressed_updates=sum(sum(r['suppressed_command_updates'].values()) for r in runs))
        scenarios.append(dict(name=label,plant=plant,profiles=profiles))
    fine=[]
    for profile in ('baseline','efficient'):
        c=StraightDock((.02,.005,.03),.20,.45,position_tolerance=.007,yaw_tolerance=.025,
                       fine_center=True,motion_profile=profile)
        result=simulate(c,deadband=.01)
        fine.append(dict(profile=profile,done=result['done'],simulated_s=result['seconds'],
                         final_pose=result['pose'],**c.response.summary()))
    return dict(recorded_run=fixture['run'],fixed_target_cases=len(fixture['cases']),
                scenarios=scenarios,fine_center_deadband_example=fine,
                physical_under_180_verified=False,
                limitations=[
                    'These plants are not calibrated to actual friction, battery, load, wheel quantization or slip.',
                    'Recorded initial geometry is reused; this is not a new physical trajectory or a replay prediction.',
                    'Fixed-target totals exclude the four live-lidar pickup stages and all other mission work.',
                    'Suppressed command updates occur concurrently with useful movement; they are not seconds saved.',
                    'The unchanged narrow passage and one-way exit can coast beyond the arrival boundary in this model.' ])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    result=compare()
    if args.output:args.output.write_text(json.dumps(result,indent=2)+'\n')
    for scenario in result['scenarios']:
        print(scenario['name'],{p:{k:v for k,v in r.items() if k!='runs'} for p,r in scenario['profiles'].items()})
    print('fine_center_deadband_example',result['fine_center_deadband_example'])
    print('Physical task under 180 seconds: NOT VERIFIED')


if __name__=='__main__':main()
