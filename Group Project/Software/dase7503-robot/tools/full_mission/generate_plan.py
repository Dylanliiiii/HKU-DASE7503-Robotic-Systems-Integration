#!/usr/bin/env python3
"""Build the physical ABCD plan in the corrected simulator map's coordinates.

This is a reproducible geometric plan, not a statement of hardware validation.
It never modifies the simulator sources or the independent D-rack test.
"""
import argparse
import ast
import hashlib
import json
import math
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
SIM = Path('simulation/navigation/gamefield/mecanum/navigation')
# Turn before approaching the delivery wall. C needs a shorter straight-in
# corridor because the END QR base occupies the space behind that drop slot.
DROP_ALIGN_DISTANCE = {'A': .30, 'B': .30, 'C': .15, 'D': .30}
# Scan distance is measured from the robot nose to the rack's near face.
# Operator requested another 3 cm back from the previous 28 cm nose gap.
QR_FRONT_GAP = .31
# Round4 field photos: move A's crossing away from standing D, while keeping
# C/D's camera standoff. Dimensions below are adjustments, not measured gaps.
A_SCAN_FORWARD_M = .05
B_SCAN_REARWARD_M = .03
D_DROP_INWARD_M = .03  # +map X: away from the aisle edge of the green zone
# Move the END QR goal along its final camera-facing heading. Rack scan poses
# remain independent of this field adjustment.
END_SCAN_FORWARD_M = .085  # +5cm from round4, at the same camera-facing yaw
EMPTY_FOOTPRINT = [[.14,.095],[.14,-.095],[-.115,-.095],[-.115,.095]]
# Ruler measurement, 2026-11-25: plate/outer legs 37 x 15 cm;
# long-edge clear opening 31.5 cm. Square, flush corner legs are an assumption.
RACK_HALF_SIZE = [.075,.185]
LEG_WIDTH = (.37-.315)/2
LEG_HALF_SPACING = [(size-LEG_WIDTH)/2 for size in (.15,.37)]
TRANSIT_RACK_MARGIN = .01
TRANSIT_CENTER = [1.20,.10,0.]
SCAN_APPROACH = {
    'A': [1.20,.10,0.],
    # Back up before crossing B, with a lower aisle staging Y to clear START's
    # base even at the ordinary Nav arrival window. Keep precise local staging.
    'B': [.361,.04,0.],
    # Run 211908 still passed almost against D. Operator measured a 39cm
    # clear corridor and 25cm total body length, with visible room behind.
    # Move another 2cm rearward from .466; keep the conservative 25.5cm
    # model body and the slow, fore/aft-first crossing. Nominal map gaps
    # are NOT real clearance measurements; see the field evidence.
    'C': [.892,.10,0.], 'D': [.446,.10,0.],
}
EXIT_DISTANCE = .36


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def world_pose(x, y, yaw=math.pi):
    return [round(2.7-x, 12), round(1.0-y, 12),
            round(math.remainder(yaw-math.pi, math.tau), 12)]


def literal_assignment(path, name):
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise ValueError(f'{name} missing from {path}')


def localization_map(root, centres):
    """Remove only occupied cells at the sixteen nominal rack feet."""
    sim = root/SIM
    with (sim/'maps/competition_car1.pgm').open('rb') as stream:
        if stream.readline().strip() != b'P5':
            raise ValueError('Expected binary PGM simulator source')
        width, height = map(int, stream.readline().split())
        if stream.readline().strip() != b'255':
            raise ValueError('Expected 8-bit PGM simulator source')
        original = stream.read()
    if len(original) != width*height:
        raise ValueError('Simulator PGM dimensions do not match pixels')
    source_yaml = (sim/'maps/competition_car1.yaml').read_text()
    resolution = float(re.search(r'^resolution:\s*(.*)$', source_yaml, re.M)[1])
    ox, oy, angle = json.loads(re.search(r'^origin:\s*(.*)$', source_yaml, re.M)[1])
    if angle != 0:
        raise ValueError('This generator expects the simulator map origin yaw of zero')
    feet = []
    for letter in 'ABCD':
        cx, cy = world_pose(*centres[letter])[:2]
        feet.extend((letter, cx+dx, cy+dy) for dx in (-.07,.07) for dy in (-.174,.174))
    output = bytearray(original)
    changed = []
    for row in range(height):
        y = oy+(height-row-.5)*resolution
        for col in range(width):
            index = row*width+col
            if original[index] >= 80:
                continue
            x = ox+(col+.5)*resolution
            near = [letter for letter, fx, fy in feet if math.hypot(x-fx,y-fy) <= .04]
            if near:
                output[index] = 254
                changed.append(dict(column=col, image_row=row, map_xy=[round(x,6),round(y,6)], rack=near[0]))
    header = f'P5\n{width} {height}\n255\n'.encode()
    yaml_text = re.sub(r'^image:.*$', 'image: localization.pgm', source_yaml, flags=re.M)
    report = dict(source=str(SIM/'maps/competition_car1.pgm'),
        changed_cells=len(changed), changes=changed, removal_radius_m=.04,
        operation='Only occupied source cells inside nominal leg patches become free; all other pixels identical',
        wall_and_start_end_bases='Preserved pixel-for-pixel; leg patches do not intersect them')
    return header+bytes(output), yaml_text.encode(), report


def build_plan(root=ROOT):
    sim = root/SIM
    photo = json.loads((sim/'photo_assumptions.json').read_text())
    centres = literal_assignment(sim/'sim_rack_mission.py', 'RACKS')
    spawn = next(line for line in (sim/'start_simulation.sh').read_text().splitlines()
                 if 'ros2 run ros_gz_sim create' in line and '-name mycar' in line)
    def arg(name):
        return float(re.search(r'(?:^|\s)'+re.escape(name)+r'\s+([-\d.]+)', spawn)[1])
    start = world_pose(arg('-x'), arg('-y'), arg('-Y'))
    start[2] = math.pi/4  # physical placement faces START, 45 deg left of aisle
    scan_offset = RACK_HALF_SIZE[0]+max(p[0] for p in EMPTY_FOOTPRINT)+QR_FRONT_GAP
    racks = []
    for letter in 'ABCD':
        x, y = centres[letter]
        dx, dy = photo['drop_positions'][letter]
        if letter == 'D':
            dx -= D_DROP_INWARD_M  # world X is opposite map X
        scan = world_pose(x+scan_offset, y)
        if letter == 'A':
            scan[0] = round(scan[0]+A_SCAN_FORWARD_M,12)
        elif letter == 'B':
            scan[0] = round(scan[0]-B_SCAN_REARWARD_M,12)
        approach = SCAN_APPROACH[letter]
        exit_pose = world_pose(dx+EXIT_DISTANCE, dy)
        racks.append(dict(rack=letter,
            scan_approach=list(approach),
            scan_shift=[approach[0], scan[1], 0.],
            scan=scan,
            pickup=world_pose(x, y),
            drop_approach=world_pose(dx+DROP_ALIGN_DISTANCE[letter], dy),
            drop=world_pose(dx, dy),
            exit=exit_pose,
            exit_clear=[exit_pose[0], TRANSIT_CENTER[1], 0.],
            scan_face='world_east', entry='forward_straight', exit_direction='reverse_straight'))
        if letter == 'D':
            rack = racks[-1]
            opposite_x = round(rack['pickup'][0]+scan_offset,12)
            rack.update(scan_path='navigate_direct',scan_face='world_west',
                scan_approach=[opposite_x,scan[1],0.],scan=[opposite_x,scan[1],math.pi],
                pickup=[*rack['pickup'][:2],math.pi],delivery_mode='reverse',exit_direction='forward_straight')
            rack.pop('scan_shift')
        else:
            racks[-1].update(scan_path='align_x_then_sideways',scan_stage_required=letter=='B')
    sources = [SIM/'photo_assumptions.json', SIM/'sim_rack_mission.py',
               SIM/'start_simulation.sh', SIM/'maps/competition_car1.yaml',
               SIM/'maps/competition_car1.pgm']
    loc_pgm, loc_yaml, loc_report = localization_map(root, centres)
    original_end = world_pose(*photo['end']['scan_pose'])
    end = [round(original_end[0]+END_SCAN_FORWARD_M*math.cos(original_end[2]), 12),
           round(original_end[1]+END_SCAN_FORWARD_M*math.sin(original_end[2]), 12),
           original_end[2]]
    return dict(mode='carry', status='prepared_offline_not_field_validated',
        map=str(SIM/'maps/competition_car1.yaml'),
        localization_map='tools/full_mission/maps/localization.yaml', frame='map',
        localization_map_sha256=dict(pgm=hashlib.sha256(loc_pgm).hexdigest(), yaml=hashlib.sha256(loc_yaml).hexdigest()),
        start_pose=start, start_departure_yaw=0.,
        exit_distance_m=EXIT_DISTANCE,
        navigation_recovery=dict(attempts=2, replan_attempts=2, distance_m=.08, speed_mps=.04, stalled_seconds=3.),
        rack_qr_search=dict(wait_seconds=2., offsets_m=[-.01,-.02,0.,.01,.02,0.], linear_mps=.03),
        end_qr_search=dict(wait_seconds=2., offsets_m=[.02,.03,0.,-.02,-.03,0.], linear_mps=.03),
        continuous_transit=True,
        end=end, end_scan_refine=True, end_from_final_exit=True,
        transit_center=list(TRANSIT_CENTER),
        racks=racks,
        scene=dict(racks={k:world_pose(*centres[k], 0.) for k in 'ABCD'},
            leg_half_spacing=LEG_HALF_SPACING, leg_width=LEG_WIDTH,
            map_leg_half_spacing=[.07,.174], physical_geometry_measured=True,
            map_leg_radius=.04, carried_leg_radius=.0275, rack_half_size=RACK_HALF_SIZE,
            transit_rack_margin_m=TRANSIT_RACK_MARGIN,
            empty_footprint=EMPTY_FOOTPRINT),
        markers={name:dict(position=world_pose(*photo[name]['position'][:2])[:2],
                          base_size=photo['base_size']) for name in ('start','end')},
        provenance=dict(source='simulation positions with physical START heading and ruler-measured rack sizes',
            world_to_map=dict(rotation_rad=math.pi, translation_m=[2.7,1.0]),
            rack_measurement=dict(outer_size_m=[.37,.15], long_edge_clear_gap_m=.315,
                inferred_leg_width_m=LEG_WIDTH, leg_half_spacing_m=LEG_HALF_SPACING,
                assumption='Square legs flush with plate corners; short-edge leg width not separately measured',
                source='User ruler measurements 2026-11-25; not inferred from lidar span'),
            d_passage_adjustment=dict(previous_x_m=.466, adjusted_x_m=.446,
                status='Legacy old-face route; current D route approaches the opposite face',
                additional_rearward_m=.02, measured_clear_corridor_m=.39,
                measured_robot_total_length_m=.25,
                source='Operator measurements 2026-11-26 and near-contact photos after run_20261125T211908_466303Z',
                limitation='Measurements give available width, not absolute map placement; retain the original footprint. A 3cm adverse map offset can still intersect START in the nominal model. Both physical gaps require field observation.'),
            source_sha256={str(p):sha256(root/p) for p in sources},
            end_scan_adjustment=dict(original_pose=original_end,
                forward_m=END_SCAN_FORWARD_M, adjusted_pose=end,
                source='2026-11-26 round4: operator confirms yaw is correct but distance too far; move another 5cm forward and search at 2/3cm offsets',
                sequence='After the final D straight exit clears the rack, refine END XY/yaw together; skip final exit_clear/transit/Nav2 detour, then accept a fresh END QR'),
            approach_selection='A/B/C retain east faces; D uses the opposite west face, with QR on both faces confirmed by the operator',
            scan_standoff=dict(robot_front_to_rack_face_m=QR_FRONT_GAP,
                per_rack_front_gap_m={k:round(QR_FRONT_GAP-(A_SCAN_FORWARD_M if k=='A' else 0.)
                    +(B_SCAN_REARWARD_M if k=='B' else 0.),3) for k in 'ABCD'},
                requested_front_gap_range_m=[.26,.34], base_to_rack_center_m=scan_offset,
                robot_front_x_m=max(p[0] for p in EMPTY_FOOTPRINT), rack_half_depth_m=RACK_HALF_SIZE[0],
                basis='Nominal geometry; head-on pose. Actual distance depends on field layout and localization.',
                selection='A crossing advances 5cm away from D; B crossing backs up 3cm based on field clearance; C/D retain their 31cm nominal nose gap'),
            transit_route=dict(
                rack_exterior_margin_m=TRANSIT_RACK_MARGIN,
                center=TRANSIT_CENTER,
                scan_sequence='A/C align X at final scan standoff then move sideways; B first centres in the aisle; D navigates directly to its opposite scan face',
                exit_distance_m=EXIT_DISTANCE,
                exit_sequence='ABC reverse 36cm; D carries backwards and exits forwards 36cm along its actual placement heading. No lateral/yaw command before clearing the rack. Final D then refines END directly.',
                rationale='D avoids the START-post gap and retains its pickup heading through both loaded Nav goals. The measured load offset preserves the original rack-centre drop reference. B retains aisle centring beside START. Separate ABC exit_clear retains rack-leg clearance.',
                limitation='The 1cm rack margin is modelled geometry, not a bound on real localization or rack placement error.'),
            delivery_alignment=dict(
                straight_in_distance_m=DROP_ALIGN_DISTANCE,
                sequence='Navigate to inner staging position; align heading and lateral position there; translate straight to drop',
                evidence='tools/full_mission/evidence/early_drop_alignment_20261125.json'),
            qr_policy='Read actual START, RACKA_*, RACKB_*, RACKC_*, RACKD_* and END at runtime; no simulated payloads',
            round3_scan_routes=dict(
                source='Operator confirms QR on both rack faces and requests C/D opposite-face evaluation; run_20261125T232123_751188Z timing and static footprint checks.',
                ABC='A/C align X at the final camera standoff then translate sideways; B first centres in the aisle beside START. Round5 changes A standoff and B staging, retaining the pickup centres.',
                D='The opposite-face route completed the physical run 235613. Round4 retains heading pi after pickup, carries backwards through the same aisle, compensates the drop for measured load offset and exits forwards.',
                C_opposite_face='Not selected: the nominal 31cm camera standoff at [1.897,-0.685,pi] intersects the padded footprint of the delivered B rack.',
                limitation='Round3 completed in 188.512 seconds. Round4 reached END scanning in 171.419 seconds but did not read END. Round5 changes need another full physical run.'),
            round5_field_adjustments=dict(
                source_run='run_20261126T002012_008216Z',
                source='Operator clearance observations and photos IMG_6943 through IMG_6946',
                a_scan_forward_m=A_SCAN_FORWARD_M,b_scan_rearward_m=B_SCAN_REARWARD_M,
                b_stage_previous_pose=[.45,.10,0.],
                b_stage_selection='Back staging up 8.9cm and shift aisle Y by -6cm to clear START; then align another 5cm rearward before crossing. Retain precise local staging.',
                d_drop_inward_map_x_m=D_DROP_INWARD_M,end_additional_forward_m=.05,
                limitation='Photos establish direction only. Coordinate shifts and nominal clearances require a new full field test.'),
            limitation='Nominal simulation geometry. No real lift, camera or driving result is inferred. '
                       'No old measured-map goal coordinates are reused.'))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=ROOT)
    p.add_argument('--output', type=Path)
    p.add_argument('--check', action='store_true')
    args = p.parse_args()
    target = args.output or args.root/'tools/full_mission/plan.json'
    expected = json.dumps(build_plan(args.root), indent=2, ensure_ascii=False)+'\n'
    centres = literal_assignment(args.root/SIM/'sim_rack_mission.py', 'RACKS')
    loc_pgm, loc_yaml, loc_report = localization_map(args.root, centres)
    assets = {'localization.pgm': loc_pgm, 'localization.yaml': loc_yaml,
              'localization_changes.json': (json.dumps(loc_report, indent=2)+'\n').encode()}
    map_dir = args.root/'tools/full_mission/maps'
    if args.check:
        if target.read_text() != expected:
            raise SystemExit('Plan differs from current simulation sources; regenerate it.')
        for name, contents in assets.items():
            if (map_dir/name).read_bytes() != contents:
                raise SystemExit('Localization map differs from source-derived output: '+name)
        print('Full ABCD plan and localization map match simulation sources and map hashes.')
    else:
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(expected)
        map_dir.mkdir(parents=True, exist_ok=True)
        for name, contents in assets.items():
            (map_dir/name).write_bytes(contents)
        print(target)


if __name__ == '__main__':
    main()
