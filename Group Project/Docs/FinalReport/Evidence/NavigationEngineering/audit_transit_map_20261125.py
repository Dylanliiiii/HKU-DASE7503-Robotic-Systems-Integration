#!/usr/bin/env python3
"""Compare four-leg transit versus whole-rack transit after delivering A.

Read-only inputs; writes only requested evidence artifacts. No robot/ROS calls.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tools/full_mission'))
from audit_geometry import Grid, audit, overlap
from decision.cargo_scene import CargoScene, compose


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--legacy-ref',default='d5af6d4c57e75c3cb12477734c825bcc79eb4305')
    args=parser.parse_args()
    args.output_dir.mkdir(parents=True,exist_ok=True)
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    before_inputs={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in (
        plan['map'],plan['map'].replace('.yaml','.pgm'),plan['localization_map'],
        plan['localization_map'].replace('.yaml','.pgm'))}
    source=subprocess.check_output(['git','show',args.legacy_ref+':ros_ws/src/decision/decision/cargo_scene.py'],cwd=ROOT,text=True)
    legacy={}
    exec(compile(source,'recorded_legacy_cargo_scene','exec'),legacy)
    scene=CargoScene(plan['scene'])
    a,b=plan['racks'][:2]
    scene.pickup('A',a['pickup']);scene.drop(a['drop'])
    state=scene.snapshot()
    grids={};paths={};checks={}
    bx,by,ba=state['standing']['B'];hx,hy=plan['scene']['rack_half_size']
    rack_poly=[compose([bx,by,ba],[x,y,0])[:2] for x,y in ((-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy))]
    for mode in ('legs_only','whole_rack'):
        grid=Grid(ROOT,plan);grid.scene(state,planner=(mode=='whole_rack'))
        if mode=='legs_only':
            grid.data=legacy['update_navigation_grid'](grid.original,grid.w,grid.h,grid.res,grid.origin,grid.layout,state)
            grid.cache={}
        path=grid.path(a['exit'],b['scan'])
        intersections=sum(overlap([compose(p,[x,y,0])[:2] for x,y in grid.footprint],rack_poly) for p in path)
        centres={k:grid.data[grid.cell(p)[1]*grid.w+grid.cell(p)[0]] for k,p in state['standing'].items()}
        checks[mode]=dict(standing_rack_centre_occupancy=centres,
            padded_robot_intersections_with_B_envelope=intersections,
            path_length_m=sum(math.dist(p[:2],q[:2]) for p,q in zip(path,path[1:])),path=path)
        grids[mode]=grid;paths[mode]=path
    full=audit(ROOT)
    assert checks['legs_only']['padded_robot_intersections_with_B_envelope']>0
    assert checks['whole_rack']['padded_robot_intersections_with_B_envelope']==0
    assert full['passed']
    for p,digest in before_inputs.items():
        assert hashlib.sha256((ROOT/p).read_bytes()).hexdigest()==digest
    report=dict(passed=True,legacy_source_ref=args.legacy_ref,
        input_map_sha256=before_inputs,
        localization_and_source_maps_unchanged=True,
        comparison='After A drop/exit, navigate to B scan using full empty-body footprint',
        checks=checks,full_mission=full,
        limitation='Static geometry/A* only. No Nav2 controller, real pose error, dynamic obstacle or hardware validation.')
    (args.output_dir/'whole_rack_transit_20261125.json').write_text(json.dumps(report,indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    import numpy as np
    fig,axes=plt.subplots(1,2,figsize=(13,5.5),constrained_layout=True)
    for ax,mode,title in zip(axes,('legs_only','whole_rack'),('Before: legs only permit passage under B','After: whole racks block transit')):
        g=grids[mode]
        im=np.array(g.data).reshape(g.h,g.w)
        im=np.where(im==100,0,np.where(im<0,180,255))
        ax.imshow(im,origin='lower',extent=[g.origin[0],g.origin[0]+g.w*g.res,g.origin[1],g.origin[1]+g.h*g.res],cmap='gray',vmin=0,vmax=255)
        for key,pose in state['standing'].items():
            poly=[compose(pose,[x,y,0])[:2] for x,y in ((-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy))]
            ax.add_patch(Polygon(poly,fill=False,edgecolor='#d94801',lw=1.5,ls='--'))
            ax.text(pose[0]+.11,pose[1],key,fontsize=12,color='#b53d00',weight='bold')
        path=np.array(paths[mode]);ax.plot(path[:,0],path[:,1],color='#0072B2',lw=2)
        ax.scatter([a['exit'][0],b['scan'][0]],[a['exit'][1],b['scan'][1]],c=['#009E73','#CC79A7'],s=40,zorder=5)
        ax.annotate('A exit',a['exit'][:2],xytext=(0,-18),textcoords='offset points',ha='center')
        ax.annotate('B scan',b['scan'][:2],xytext=(0,-18),textcoords='offset points',ha='center')
        ax.set_title(title,fontsize=12)
        ax.set_xlabel('Simulation map x (m)');ax.set_ylabel('Simulation map y (m)')
        ax.set_aspect('equal');ax.set_xlim(-.34,2.74);ax.set_ylim(-1.04,1.04)
    fig.suptitle('All standing racks are transit obstacles; controlled entry/exit remains separate',fontsize=13)
    fig.text(.5,.005,'Static geometry only: complete ABCD route passed 23 segments / 9 scenes. Source and localization maps unchanged.',ha='center',fontsize=9)
    fig.savefig(args.output_dir/'whole_rack_transit_20261125.png',dpi=150)
    print(json.dumps(dict(passed=report['passed'],
        legacy_B_intersections=checks['legs_only']['padded_robot_intersections_with_B_envelope'],
        current_B_intersections=checks['whole_rack']['padded_robot_intersections_with_B_envelope'],
        full_segments=len(full['segments']),scene_revisions=full['scene_revisions']),indent=2))


if __name__=='__main__':main()
