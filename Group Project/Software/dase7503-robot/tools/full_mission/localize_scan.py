"""Fit a START scan to the corrected simulation grid; no ROS or motor commands.

Search the known START area first. Distance padding avoids treating returns just
outside the cropped image as arbitrary 20 cm errors. No score stops the mission.
"""
import json
import math
import os
import time
from pathlib import Path

import numpy as np
import yaml


def load_field(path):
    meta = yaml.safe_load(Path(path).read_text())
    image_path = Path(path).parent / meta['image']
    try:
        import cv2
        image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    except ImportError:
        from PIL import Image
        image = np.array(Image.open(image_path).convert('L'))
    if image is None:
        raise ValueError(f'Cannot read map image: {image_path}')
    res = float(meta['resolution'])
    padding = math.ceil(4.2/res)
    free = np.pad(image > 80, padding, constant_values=True)
    try:
        import cv2
        distances = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)*res
    except ImportError:
        from scipy.ndimage import distance_transform_edt
        distances = distance_transform_edt(free)*res
    return meta, image, distances, padding


def register(points, map_path, start_pose, laser_xyz=(.1209, 0., 0.), laser_yaw=0.):
    started = time.perf_counter()
    meta, image, field, pad = load_field(map_path)
    res = float(meta['resolution'])
    ox, oy, map_yaw = meta['origin']
    cm, sm = math.cos(map_yaw), math.sin(map_yaw)
    points = np.asarray(points, dtype=np.float64)
    points = points[np.isfinite(points).all(axis=1)]
    radii = np.linalg.norm(points, axis=1)
    points = points[(radii > .15) & (radii <= 4.)]
    if not len(points):
        raise ValueError('雷达没有有效距离数据。')
    cl, sl = math.cos(laser_yaw), math.sin(laser_yaw)
    # Transform laser endpoints into base_link before fitting the base pose.
    points_base = points @ np.array([[cl, sl], [-sl, cl]]) + laser_xyz[:2]

    def errors(xy, angle):
        c, s = math.cos(angle), math.sin(angle)
        transformed = points_base @ np.array([[c, s], [-s, c]])
        world = xy[:, None, :] + transformed[None, :, :] - [ox, oy]
        gx = (world[:, :, 0]*cm + world[:, :, 1]*sm)/res - .5 + pad
        gy = image.shape[0] - .5 - (-world[:, :, 0]*sm + world[:, :, 1]*cm)/res + pad
        gx = np.clip(gx, 0, field.shape[1]-1.001)
        gy = np.clip(gy, 0, field.shape[0]-1.001)
        ix, iy = gx.astype(int), gy.astype(int)
        dx, dy = gx-ix, gy-iy
        return ((1-dx)*(1-dy)*field[iy, ix] + dx*(1-dy)*field[iy, ix+1]
                + (1-dx)*dy*field[iy+1, ix] + dx*dy*field[iy+1, ix+1])

    def search(xy, angles):
        rows = []
        for angle in angles:
            # Bounded batches keep memory small on the Pi.
            for first in range(0, len(xy), 128):
                batch = xy[first:first+128]
                e = errors(batch, angle)
                scores = np.minimum(e, .2).mean(axis=1)
                idx = int(scores.argmin())
                rows.append((float(scores[idx]), *map(float, batch[idx]), float(angle)))
        return sorted(rows)

    x, y, yaw = start_pose
    xy = np.array([(x+dx, y+dy) for dx in np.arange(-.36, .361, .04)
                   for dy in np.arange(-.36, .361, .04)])
    coarse = search(xy, yaw + np.deg2rad(np.arange(-70., 70.1, 4.)))
    seeds = []
    for row in coarse:
        if all(math.hypot(row[1]-b[1], row[2]-b[2]) > .12 or
               abs(math.remainder(row[3]-b[3], math.tau)) > .15 for b in seeds):
            seeds.append(row)
        if len(seeds) == 3:
            break
    candidates = []
    for _, x, y, a in seeds:
        grid = np.array([(x+dx, y+dy) for dx in np.arange(-.05, .051, .01)
                         for dy in np.arange(-.05, .051, .01)])
        best = search(grid, a + np.deg2rad(np.arange(-4., 4.01, .5)))[0]
        score, x, y, a = best
        # Final millimetre-scale refinement changes fit precision, not accuracy.
        grid = np.array([(x+dx, y+dy) for dx in np.arange(-.008, .0081, .002)
                         for dy in np.arange(-.008, .0081, .002)])
        score, x, y, a = search(grid, a+np.deg2rad(np.arange(-.5, .501, .1)))[0]
        e = errors(np.array([[x, y]]), a)[0]
        c, s = math.cos(a), math.sin(a)
        lx, ly = laser_xyz[:2]
        candidates.append(dict(base_pose=[x, y, math.remainder(a, math.tau)],
            laser_pose=[x+c*lx-s*ly, y+s*lx+c*ly, math.remainder(a+laser_yaw, math.tau)],
            mean_capped_error_m=score, within_5cm=float((e < .05).mean()),
            within_10cm=float((e < .1).mean())))
    candidates.sort(key=lambda r: r['mean_capped_error_m'])
    return dict(map=str(map_path), points_used=len(points), candidates=candidates,
                elapsed_seconds=time.perf_counter()-started, start_prior=list(start_pose),
                search='START vicinity +/-0.36 m, heading +/-70 deg, then local refinement',
                automatically_applied=False)


def main():
    here = Path(__file__).resolve().parent
    repo = here.parent.parent
    output = Path(os.environ['DASE_FIELD_RUN'])
    source = json.loads((output/'observation.json').read_text())
    scan = source['latest']['scan']
    plan = json.loads((here/'plan.json').read_text())
    geometry = yaml.safe_load((repo/'navigation/dase7503_nav/config/robot_geometry.yaml').read_text())
    report = register(scan['points'], Path(os.environ['DASE_FIELD_MAP']), plan['start_pose'],
                      geometry['laser_xyz'], geometry['laser_rpy'][2])
    report['input_scan_stamp'] = scan['stamp']
    (output/'registration.json').write_text(json.dumps(report, indent=2)+'\n')
    best = report['candidates'][0]
    print('仿真地图起点定位:', best['base_pose'], '5cm 内匹配比例:', round(best['within_5cm'], 3),
          '计算秒数:', round(report['elapsed_seconds'], 2), flush=True)


if __name__ == '__main__':
    main()
