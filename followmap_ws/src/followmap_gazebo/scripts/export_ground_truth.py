#!/usr/bin/env python3
"""Rasterise a world's static collisions at LiDAR height into a map_server PGM + YAML.

  export_ground_truth.py OUT_DIR WORLD [WORLD ...]

Cells are labelled as an ideal LiDAR mapper would see them:
  free     reachable from the robot's start at the origin
  occupied obstacle surface next to a free cell
  unknown  everything else, including the inside of solid obstacles. A LiDAR can't see
           in there, so counting it as occupied would penalise every map's IoU.
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy import ndimage

RES = 0.05       # m per cell
LIDAR_Z = 0.26   # must match lidar_link's height in robot.urdf.xacro
EPS = 1e-6       # edges often fall exactly on cell centres; count those as solid
MARGIN = 0.5     # m of padding around the world
FREE, OCCUPIED, UNKNOWN = 254, 0, 205
SKIP_MODELS = {'person_proxy'}
SKIP_INCLUDES = {'model://sun', 'model://ground_plane'}


def pose(element):
    values = [float(v) for v in (element.findtext('pose') or '0 0 0 0 0 0').split()]
    x, y, z, roll, pitch, yaw = values
    if abs(roll) > 1e-6 or abs(pitch) > 1e-6:
        raise ValueError(f'{element.get("name")}: roll/pitch is not supported')
    return x, y, z, yaw


def compose(a, b):
    c, s = math.cos(a[3]), math.sin(a[3])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], a[3] + b[3])


def shapes(world_file):
    """Yield (x, y, yaw, kind, dims) for each static collision crossing the LiDAR plane."""
    world = ET.parse(world_file).getroot().find('world')
    for inc in world.findall('include'):
        if inc.findtext('uri') not in SKIP_INCLUDES:
            raise ValueError(f'unsupported include: {inc.findtext("uri")}')
    for model in world.findall('model'):
        if model.get('name') in SKIP_MODELS:
            continue
        if model.findtext('static') not in ('true', '1'):
            raise ValueError(f'{model.get("name")}: only static models are supported')
        for link in model.findall('link'):
            for col in link.findall('collision'):
                x, y, z, yaw = compose(compose(pose(model), pose(link)), pose(col))
                geom = col.find('geometry')
                if geom.find('box') is not None:
                    sx, sy, height = map(float, geom.findtext('box/size').split())
                    kind, dims = 'box', (sx, sy)
                elif geom.find('cylinder') is not None:
                    height = float(geom.findtext('cylinder/length'))
                    kind, dims = 'cylinder', (float(geom.findtext('cylinder/radius')),)
                else:
                    raise ValueError(f'{model.get("name")}: only boxes and cylinders are supported')
                if abs(LIDAR_Z - z) <= height / 2:
                    yield x, y, yaw, kind, dims


def rasterise(world_file):
    """Return (solid, origin): solid[row, col] with row 0 at the lowest y."""
    items = list(shapes(world_file))
    half = []
    for _, _, yaw, kind, dims in items:
        if kind == 'box':
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            half.append(((c * dims[0] + s * dims[1]) / 2, (s * dims[0] + c * dims[1]) / 2))
        else:
            half.append((dims[0], dims[0]))
    x0 = min(i[0] - h[0] for i, h in zip(items, half)) - MARGIN
    y0 = min(i[1] - h[1] for i, h in zip(items, half)) - MARGIN
    x1 = max(i[0] + h[0] for i, h in zip(items, half)) + MARGIN
    y1 = max(i[1] + h[1] for i, h in zip(items, half)) + MARGIN
    # Snap to the grid so the world origin falls on a cell corner
    x0, y0 = math.floor(x0 / RES) * RES, math.floor(y0 / RES) * RES
    cols, rows = math.ceil((x1 - x0) / RES), math.ceil((y1 - y0) / RES)
    gx, gy = np.meshgrid(x0 + (np.arange(cols) + 0.5) * RES, y0 + (np.arange(rows) + 0.5) * RES)

    solid = np.zeros((rows, cols), bool)
    for x, y, yaw, kind, dims in items:
        dx, dy = gx - x, gy - y
        if kind == 'box':
            c, s = math.cos(yaw), math.sin(yaw)
            solid |= ((np.abs(c * dx + s * dy) <= dims[0] / 2 + EPS)
                      & (np.abs(-s * dx + c * dy) <= dims[1] / 2 + EPS))
        else:
            solid |= np.hypot(dx, dy) <= dims[0] + EPS
    return solid, (x0, y0)


def to_cell(x, y, origin):
    return int((y - origin[1]) // RES), int((x - origin[0]) // RES)


def ground_truth(world_file):
    solid, origin = rasterise(world_file)
    regions, _ = ndimage.label(~solid)
    start = regions[to_cell(0.0, 0.0, origin)]
    if start == 0:
        raise ValueError('the robot start (0, 0) is inside an obstacle')
    if start == regions[0, 0]:
        raise ValueError('the world is not enclosed: free space leaks outside')
    free = regions == start
    grid = np.full(solid.shape, UNKNOWN, np.uint8)
    grid[solid & ndimage.binary_dilation(free, np.ones((3, 3)))] = OCCUPIED
    grid[free] = FREE
    return grid, origin


def main(out_dir, *world_files):
    for world_file in world_files:
        grid, (x0, y0) = ground_truth(world_file)
        base = Path(out_dir) / Path(world_file).stem
        with open(f'{base}.pgm', 'wb') as f:
            f.write(b'P5\n%d %d\n255\n' % grid.shape[::-1])
            f.write(np.flipud(grid).tobytes())   # image row 0 is the highest y
        Path(f'{base}.yaml').write_text(
            f'image: {base.name}.pgm\nmode: trinary\nresolution: {RES}\n'
            f'origin: [{x0:.3f}, {y0:.3f}, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        print(f'{base}.pgm: {grid.shape[1]}x{grid.shape[0]}, '
              f'{(grid == FREE).sum() * RES ** 2:.1f} m2 free')


if __name__ == '__main__':
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
