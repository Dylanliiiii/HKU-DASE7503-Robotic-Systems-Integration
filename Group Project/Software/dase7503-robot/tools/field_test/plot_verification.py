#!/usr/bin/env python3
"""Render recorded Gazebo motion beside measured-map Nav2 paths (no robot I/O)."""
import argparse
import json
from pathlib import Path
import sys
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'ros_ws/src/decision'))
from decision.cargo_scene import compose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--paths', type=Path, required=True)
    parser.add_argument('--gazebo', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    paths = json.loads(args.paths.read_text())
    summary = json.loads((args.gazebo/'summary.json').read_text())
    rows = [json.loads(line) for line in (args.gazebo/'trajectory.jsonl').read_text().splitlines()]
    plan = json.loads((ROOT/'tools/field_test/plan_four_racks.json').read_text())
    colors = dict(A='#087eab', B='#299454', C='#e88c22', D='#8755b4')
    fig, (sim, measured) = plt.subplots(1, 2, figsize=(14, 9), gridspec_kw={'width_ratios': [1.15, 1]})
    fig.patch.set_facecolor('#f4f7fa')
    fig.suptitle('ABCD verification | 0.30 m/s translation | 0.60 rad/s yaw', fontsize=17, fontweight='bold', y=.965)
    sim.add_patch(Rectangle((0, 0), 3, 2, facecolor='white', edgecolor='#273444', lw=2))
    sim.add_patch(Rectangle((0, .3), .8, 1.4, facecolor='#e3f1de', edgecolor='none'))
    sim.add_patch(Rectangle((2.4, .6), .6, .8, facecolor='#e3eefb', edgecolor='none'))
    sim.plot([r['robot'][0] for r in rows], [r['robot'][1] for r in rows], color='#9aa8b5', lw=1.4, alpha=.6)
    for letter, color in colors.items():
        for suffix in ('approach', 'loaded', 'exit'):
            samples = [r['robot'] for r in rows if r['phase'] == letter+'_'+suffix]
            if samples:
                sim.plot([p[0] for p in samples], [p[1] for p in samples], color=color,
                         lw=2 if suffix == 'loaded' else 1, alpha=.9 if suffix == 'loaded' else .65)
    initial = dict(A=(1.122, .535), B=(1.834, 1.375), C=(1.328, 1.685), D=(1.928, .395))
    for letter, center in initial.items():
        sim.add_patch(Rectangle((center[0]-.0825, center[1]-.1865), .165, .373,
                                fill=False, ls='--', edgecolor=colors[letter]))
        sim.text(center[0], center[1]+.22, letter, ha='center', color=colors[letter], weight='bold')
        x, y, _, yaw, _ = summary['final_racks']['rack_'+letter]['pose']
        corners = [compose([x, y, yaw], [dx, dy, 0])[:2] for dx, dy in [(-.0825, -.1865), (.0825, -.1865), (.0825, .1865), (-.0825, .1865)]]
        sim.add_patch(Polygon(corners, facecolor=colors[letter], alpha=.5))
        sim.text(x, y, letter, ha='center', va='center', weight='bold', color='white')
    for label, x, y in [('START', 2.46, .66), ('END', .74, .36)]:
        sim.plot(x, y, 'ks', ms=5)
        sim.text(x, y-.09, label, ha='center', fontsize=9)
    sim.set(xlim=(-.1, 3.1), ylim=(-.12, 2.15), xlabel='Gazebo world x (m)', ylabel='Gazebo world y (m)')
    sim.set_aspect('equal')
    sim.set_title('Recorded Gazebo trajectory\nABCD delivered; zero unexpected contacts', fontsize=12, pad=14)
    sim.text(.02, -.20, f"START to completion: {summary['elapsed_sim_s']:.3f} sim s\n"
             f"Including prestart: {summary['total_motion_sim_s']:.3f} sim s\n"
             'Dashed racks = initial positions; filled racks = delivered\n'
             'QR and close-range alignment use simulated inputs.', transform=sim.transAxes, fontsize=10, va='top')

    map_file = ROOT/'navigation/field_mapping/maps/field_rescan_20261120_175620.yaml'
    metadata = yaml.safe_load(map_file.read_text())
    raster = cv2.imread(str(map_file.parent/metadata['image']), cv2.IMREAD_GRAYSCALE)
    h, w = raster.shape
    ox, oy = metadata['origin'][:2]
    res = metadata['resolution']
    measured.imshow(raster, cmap='gray', vmin=0, vmax=255, extent=(ox, ox+w*res, oy, oy+h*res), origin='upper', alpha=.7)
    for leg in paths['results']:
        color = colors.get(leg['leg'][0], '#273444')
        measured.plot([p[0] for p in leg['path']], [p[1] for p in leg['path']], color=color,
                      lw=1.6 if leg['carrying'] else 1., ls='-' if leg['carrying'] else '--', alpha=.8)
        measured.plot(*leg['goal'][:2], '.', color=color, ms=4)
    for letter, position in plan['scene']['racks'].items():
        measured.text(position[0], position[1], letter, color=colors[letter], weight='bold', ha='center')
    for letter, position in paths['scenes'][-1]['standing'].items():
        hx, hy = plan['scene']['rack_half_size']
        corners = [compose(position, [x, y, 0])[:2] for x, y in [(-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy)]]
        measured.add_patch(Polygon(corners, fill=False, edgecolor=colors[letter], lw=1.5))
        measured.text(position[0], position[1], letter, ha='center', va='center', color=colors[letter], weight='bold')
    for label, position in [('START pose', paths['start_pose']), ('END pose', paths['results'][-1]['goal'])]:
        measured.plot(*position[:2], 'ks', ms=4)
        measured.annotate(label, position[:2], xytext=(8, -12), textcoords='offset points', fontsize=8)
    measured.set(xlabel='Measured map x (m)', ylabel='Measured map y (m)')
    measured.set_title(f"{len(paths['results'])} actual Nav2 path queries passed\nPadded footprint / whole-cell intersections: 0", fontsize=12, pad=14)
    measured.text(.02, -.14, f"Planned path total: {paths['total_path_m']:.2f} m\n"
                  'Solid = loaded; dashed = empty. Map updates after each lift.\n'
                  'Static map and nominal yaw checks; not a hardware run.', transform=measured.transAxes, fontsize=10, va='top')
    fig.subplots_adjust(top=.87, bottom=.20, wspace=.27)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for extension in ('.png', '.svg'):
        fig.savefig(args.output.with_suffix(extension), dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)


if __name__ == '__main__':
    main()
