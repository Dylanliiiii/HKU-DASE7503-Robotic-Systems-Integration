"""Offline scan-to-measured-map candidates; never sends a pose or motor command."""
from pathlib import Path
import json, math, os
import cv2
import numpy as np
import yaml

root = Path(os.environ['DASE_FIELD_RUN'])
source = json.loads((root / 'observation.json').read_text())
map_path = Path(os.environ['DASE_FIELD_MAP'])
meta = yaml.safe_load(map_path.read_text())
img = cv2.imread(str(map_path.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
h, w = img.shape
res = float(meta['resolution'])
ox, oy, _ = meta['origin']
distance = cv2.distanceTransform((img > 80).astype(np.uint8), cv2.DIST_L2, 5) * res
points = np.asarray(source['latest']['scan']['points'], dtype=np.float32)
points = points[np.linalg.norm(points, axis=1) > .15]

def costs(xy, angle):
    c, s = np.cos(angle), np.sin(angle)
    rotated = points @ np.array([[c, s], [-s, c]], dtype=np.float32)
    world = xy[:, None, :] + rotated[None, :, :]
    ix = np.floor((world[:, :, 0] - ox) / res).astype(int)
    iy = h - 1 - np.floor((world[:, :, 1] - oy) / res).astype(int)
    valid = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    errors = distance[np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1)]
    errors[~valid] = .2
    return np.minimum(errors, .2).mean(axis=1), errors

xs = np.arange(ox + .15, ox + w * res - .15, .10)
ys = np.arange(oy + .15, oy + h * res - .15, .10)
xy = np.array([(x, y) for x in xs for y in ys], dtype=np.float32)
ix = np.floor((xy[:, 0] - ox) / res).astype(int)
iy = h - 1 - np.floor((xy[:, 1] - oy) / res).astype(int)
xy = xy[(img[iy, ix] > 240) & (distance[iy, ix] > .10)]
candidates = []
for angle in np.deg2rad(np.arange(-180, 180, 5)):
    score, _ = costs(xy, angle)
    for i in np.argsort(score)[:4]:
        candidates.append((float(score[i]), float(xy[i, 0]), float(xy[i, 1]), float(angle)))
seeds = []
for candidate in sorted(candidates):
    _, x, y, a = candidate
    if all(math.hypot(x - b[1], y - b[2]) > .3 or
           abs(math.atan2(math.sin(a - b[3]), math.cos(a - b[3]))) > .35 for b in seeds):
        seeds.append(candidate)
    if len(seeds) == 6:
        break
refined = []
for _, x, y, angle in seeds:
    grid = np.array([(x + dx, y + dy) for dx in np.arange(-.12, .121, .01)
                     for dy in np.arange(-.12, .121, .01)], dtype=np.float32)
    best = None
    for a in angle + np.deg2rad(np.arange(-5, 5.01, .5)):
        score, errors = costs(grid, a)
        i = int(np.argmin(score))
        row = dict(mean_capped_error_m=float(score[i]),
                   laser_pose=[float(grid[i, 0]), float(grid[i, 1]), float(a)],
                   within_5cm=float((errors[i] < .05).mean()),
                   within_10cm=float((errors[i] < .10).mean()))
        row['base_pose'] = [row['laser_pose'][0] - .1209 * math.cos(a),
                            row['laser_pose'][1] - .1209 * math.sin(a), float(a)]
        if best is None or row['mean_capped_error_m'] < best['mean_capped_error_m']:
            best = row
    refined.append(best)
# The operator puts the robot in the measured START area before run.
# Prefer this known area over the 180-degree-symmetric far end of the field.
refined.sort(key=lambda r: (math.hypot(r['base_pose'][0]-.12, r['base_pose'][1]+.167) > .65, r['mean_capped_error_m']))
report = dict(map=str(map_path), points_used=len(points), candidates=refined,
              input_scan_stamp=source['latest']['scan']['stamp'], automatically_applied=False)
(root / 'registration.json').write_text(json.dumps(report, indent=2) + '\n')
canvas = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
canvas = cv2.resize(canvas, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
x, y, a = refined[0]['laser_pose']
c, s = math.cos(a), math.sin(a)
world = points @ np.array([[c, s], [-s, c]]) + [x, y]
def pixel(x, y): return (round((x - ox) / res * 4), round((h - 1 - (y - oy) / res) * 4))
for p in world:
    cv2.circle(canvas, pixel(*p), 2, (0, 0, 255), -1)
bx, by, _ = refined[0]['base_pose']
cv2.circle(canvas, pixel(bx, by), 8, (255, 0, 0), -1)
cv2.arrowedLine(canvas, pixel(bx, by), pixel(bx + .25*c, by + .25*s), (255, 0, 0), 3)
cv2.imwrite(str(root / 'scan_map_alignment.png'), canvas)
print('定位拟合:', refined[0]['base_pose'], '5cm 内匹配比例:', round(refined[0]['within_5cm'], 3), flush=True)
