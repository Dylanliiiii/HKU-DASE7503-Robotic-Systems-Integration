#!/usr/bin/env python3
"""Offline geometric reachability, using no ROS, controller, camera or robot.

A* here is evidence of static free space only; it is not a Nav2 execution.
Whole occupied cells and the current robot/load polygon are checked. Straight
entry, final placement and reverse exit are checked separately at 5 mm steps.
"""
import argparse
import heapq
import json
import math
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'ros_ws/src/decision'))
from decision.cargo_scene import CargoScene, compose, planner_footprint, update_navigation_grid, reorient_loaded_base


def overlap(poly, box):
    axes = [(1.,0.), (0.,1.)]
    for a,b in zip(poly, poly[1:]+poly[:1]):
        axes.append((-(b[1]-a[1]), b[0]-a[0]))
    for ax,ay in axes:
        pp = [ax*x+ay*y for x,y in poly]
        bb = [ax*x+ay*y for x,y in box]
        if max(pp) < min(bb)-1e-10 or max(bb) < min(pp)-1e-10:
            return False
    return True


class Grid:
    def __init__(self, root, plan):
        yaml = root/plan['map']
        config = yaml.read_text()
        self.res = float(re.search(r'^resolution:\s*(.*)$',config,re.M)[1])
        self.origin = json.loads(re.search(r'^origin:\s*(.*)$',config,re.M)[1])
        image = yaml.parent/re.search(r'^image:\s*(.*)$',config,re.M)[1].strip()
        with image.open('rb') as f:
            assert f.readline().strip() == b'P5'
            self.w,self.h = map(int, f.readline().split())
            assert f.readline().strip() == b'255'
            pixels = f.read()
        self.original = [100 if pixels[(self.h-1-row)*self.w+col]<80 else
                         -1 if pixels[(self.h-1-row)*self.w+col]<240 else 0
                         for row in range(self.h) for col in range(self.w)]
        self.layout = plan['scene']

    def scene(self, state, docking_rack=None, planner=False):
        self.data = update_navigation_grid(self.original, self.w,self.h,self.res,
                                          self.origin,self.layout,state,docking_rack=docking_rack)
        footprint = planner_footprint(state['footprint']) if planner else state['footprint']
        # Match costmap padFootprint/sign0: apply the existing 1 cm padding.
        # Transit uses the enclosing planner polygon; dock uses actual geometry.
        self.footprint = [[x+((x>0)-(x<0))*.01, y+((y>0)-(y<0))*.01]
                          for x,y in footprint]
        self.cache={}

    def cell(self, p):
        return (int((p[0]-self.origin[0])/self.res),int((p[1]-self.origin[1])/self.res))

    def point(self, cell):
        return [self.origin[0]+(cell[0]+.5)*self.res,self.origin[1]+(cell[1]+.5)*self.res,0.]

    def free(self, p):
        poly=[compose(p,[x,y,0.])[:2] for x,y in self.footprint]
        xmin,ymin=self.cell([min(x for x,y in poly),min(y for x,y in poly)])
        xmax,ymax=self.cell([max(x for x,y in poly),max(y for x,y in poly)])
        if xmin<0 or ymin<0 or xmax>=self.w or ymax>=self.h:
            return False
        r=self.res
        for y in range(ymin,ymax+1):
            for x in range(xmin,xmax+1):
                if self.data[y*self.w+x] == 0:
                    continue
                a=self.origin[0]+x*r; b=self.origin[1]+y*r
                if overlap(poly, [[a,b],[a+r,b],[a+r,b+r],[a,b+r]]):
                    return False
        return True

    def free_cell(self, cell):
        if cell not in self.cache:
            self.cache[cell]=self.free(self.point(cell))
        return self.cache[cell]

    def straight(self,a,b):
        n=max(1,math.ceil(math.dist(a[:2],b[:2])/.005),math.ceil(abs(math.remainder(b[2]-a[2],math.tau))/.01))
        da=math.remainder(b[2]-a[2],math.tau)
        for i in range(n+1):
            p=[a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n,a[2]+da*i/n]
            if not self.free(p):
                raise ValueError(f'Footprint intersects static occupied cell at {p}')
        return n+1

    def path(self,a,b):
        start,goal=self.cell(a),self.cell(b)
        self.straight(a,self.point(start)); self.straight(self.point(goal),b)
        if not self.free_cell(start) or not self.free_cell(goal):
            raise ValueError('A* endpoint footprint collides')
        frontier=[(0.,start)]; costs={start:0.}; previous={}
        while frontier:
            _,u=heapq.heappop(frontier)
            if u==goal:
                route=[goal]
                while route[-1]!=start:route.append(previous[route[-1]])
                return [a]+[self.point(c) for c in reversed(route)]+[b]
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                v=(u[0]+dx,u[1]+dy)
                if not (0<=v[0]<self.w and 0<=v[1]<self.h) or not self.free_cell(v):continue
                if dx and dy and (not self.free_cell((u[0]+dx,u[1])) or not self.free_cell((u[0],u[1]+dy))):continue
                cost=costs[u]+math.hypot(dx,dy)
                if cost < costs.get(v,float('inf')):
                    costs[v]=cost;previous[v]=u
                    heapq.heappush(frontier,(cost+math.dist(v,goal),v))
        raise ValueError('No static footprint path exists')


def audit(root=ROOT):
    plan=json.loads((root/'tools/full_mission/plan.json').read_text())
    grid=Grid(root,plan); scene=CargoScene(plan['scene'])
    result={'passed':False,'method':'8-connected A*, entire occupied cells, 1cm footprint padding; straight segments at 5mm',
            'limitation':'Static free-space calculation only; not Nav2/DWB/AMCL, real QR, real lift or hardware validation. Navigation arrival error and a 10cm field/map position error are not covered by this result.',
            'required_order':list('ABCD'),'transit_policy':'whole standing rack envelopes; only physical entry/exit audit opens the selected rack', 'segments':[]}
    current=plan['start_pose']
    center=plan['transit_center']
    def segment(name,target,straight=False,docking_rack=None):
        nonlocal current
        grid.scene(scene.snapshot(), docking_rack=docking_rack, planner=not straight)
        if straight:
            count=grid.straight(current,target); path=[current,target]
        else:
            path=grid.path(current,target);count=len(path)
        result['segments'].append({'name':name,'kind':'straight' if straight else 'geometric_A_star',
            'docking_rack_open_for_physical_audit_only':docking_rack,
            'footprint_model':'actual_body_load_polygon' if straight else 'circumscribed_planner_polygon',
            'checked_footprint':grid.footprint,
            'scene_revision':scene.revision,'carried':scene.attached['rack'] if scene.attached else None,
            'start':current,'goal':target,'samples':count,'length_m':sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:])),
            'path':path})
        current=target
    segment('start_turn',[*current[:2],0.],True)
    for index,rack in enumerate(plan['racks']):
        key=rack['rack']
        scan_path=rack.get('scan_path','staged')
        if scan_path!='navigate_direct':segment(key+'_empty_middle',center)
        segment(key+'_scan_approach',rack['scan_approach'])
        # Runtime refines the Nav arrival at this same staging pose before the
        # sideways motion. Nominal geometry has zero correction here; this
        # audit does not assume every possible Nav arrival error is clear.
        if scan_path=='align_x_then_sideways':
            if rack.get('scan_stage_required',False):
                segment(key+'_scan_approach_center',rack['scan_approach'],True)
            segment(key+'_scan_x_align',[rack['scan'][0],current[1],rack['scan'][2]],True)
            segment(key+'_scan',rack['scan'],True)
        elif scan_path=='navigate_direct':
            segment(key+'_scan',rack['scan'],True)
        else:
            segment(key+'_scan_approach_center',rack['scan_approach'],True)
            segment(key+'_scan_shift',rack['scan_shift'],True)
            segment(key+'_scan',rack['scan'],True)
        reverse = rack.get('delivery_mode','forward') == 'reverse'
        pickup = compose(rack['pickup'],[-.01,0.,0.]) if reverse else rack['pickup']
        segment(key+'_entry',pickup,True,docking_rack=key)
        scene.pickup(key,pickup)
        drop_approach,drop = rack['drop_approach'],rack['drop']
        if reverse:
            attachment = scene.attached['relative_pose']
            drop_approach = reorient_loaded_base(drop_approach,rack['pickup'][2],attachment)
            drop = reorient_loaded_base(drop,rack['pickup'][2],attachment)
            segment(key+'_loaded_middle',[*center[:2],rack['pickup'][2]])
        elif 'carry_heading' in rack:
            segment(key+'_loaded_middle',[*center[:2],rack['pickup'][2]])
            segment(key+'_loaded_turn',[*center[:2],rack['carry_heading']],True)
        else:segment(key+'_loaded_middle',center)
        segment(key+'_carry',drop_approach)
        segment(key+'_place',drop,True)
        scene.drop(drop)
        exit_pose = compose(drop,[plan['exit_distance_m'],0.,0.]) if reverse else rack['exit']
        segment(key+'_exit',exit_pose,True,docking_rack=key)
        if not (plan.get('end_from_final_exit',False) and index==len(plan['racks'])-1):
            segment(key+'_exit_clear',rack['exit_clear'],True)
    end=plan['end']
    if plan.get('end_from_final_exit',False):
        segment('end_scan_direct',end,True)
    else:
        segment('end_middle',center)
        segment('end_approach',[*end[:2],0.])
        segment('end_face',end,True)
        if plan.get('end_scan_refine', False):
            segment('end_scan_center',end,True)
    result['passed']=True
    result['scene_revisions']=scene.revision+1
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    result=audit()
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='segments'},indent=2))
    print('Segments checked:',len(result['segments']))

if __name__=='__main__':main()
