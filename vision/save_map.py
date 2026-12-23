"""Draw the car park map from the last mapping drive, without the parked cars.

    python3 vision/save_map.py [output name, default maps/car_park]

Run it after the mapping drive (bash start.sh drive mapping); Gazebo may be open or closed. It takes about
a minute and writes NAME.png and NAME.yaml in the format of the ROS 2 map server.

START is the place where the robot starts, so the map uses the same coordinates as data/bays.csv. The rest
of the start error is removed by fitting the outer walls to the plan. Tires inside the bays are erased:
cars come and go, only walls and pillars stay. Points outside the building are dropped.
"""
import csv
from math import cos, degrees, pi, radians, sin
from pathlib import Path
import struct
import sys
import zlib

import numpy as np

from map_refiner import FREE, OCCUPIED, UNKNOWN, Drive, draw, place, refine

ROOT = Path(__file__).resolve().parent.parent
DRIVE = ROOT / 'results/map_drive.npz'    # written by map_recorder.py
START = (-29.7, -36.65, -pi / 2)    # robot start in scripts/prepare.py: x, y, heading
# Tires reach 1.62 m from the bay centre. The nearest pillar face is at 2.73 m and must stay.
WALLS = (41.76, 44.76)              # inner faces of the outer walls at +/- x and +/- y, from the building plan
ERASE = (4.6, 2.7)                  # length and width erased in each bay, metres
BUILDING = (84.6, 90.6)             # outer walls plus 0.3 m; beyond them only the ramps are seen through the gates
RESOLUTION = .05
SHADES = {FREE: 254, OCCUPIED: 0, UNKNOWN: 205}     # grey values of the map server


def align(xy):
    """Small move and turn (x, y, angle) that fits the drawn outer walls to the building plan.

    A start heading that is 0.2 degrees off moves the far end of the car park by 0.3 m. Only the outer
    walls are used; the pillars stay independent and show whether the shape of the map is right.
    """
    fix = np.zeros(3)
    for reach in (1.2, .8, .5, .3, .3, .3):
        now = shift(xy, fix)
        rows, errors = [], []
        for axis in (0, 1):
            for side in (-1, 1):
                gap = now[:, axis] - side * WALLS[axis]
                along = now[:, 1 - axis]
                on = (np.abs(gap) < reach) & (np.abs(along) < (43, 33)[axis])     # not the gate corners
                row = np.zeros((on.sum(), 3))
                row[:, axis] = 1
                row[:, 2] = -now[on, 1] if axis == 0 else now[on, 0]
                weight = 1 / np.sqrt(max(1, on.sum()))      # every wall counts the same
                rows.append(row * weight)
                errors.append(gap[on] * weight)
        fix -= np.linalg.lstsq(np.concatenate(rows), np.concatenate(errors), rcond=None)[0]
    return fix


def shift(xy, fix):
    c, s = cos(fix[2]), sin(fix[2])
    return xy @ np.array(((c, s), (-s, c))) + fix[:2]


def build(drive):
    """Mapping drive -> (map with cars, map without cars, origin, move and turn made by align)."""
    pose = refine(drive, START)
    fix = align(np.concatenate([place(p, q) for p, q in zip(drive.points, pose)]).astype(float))
    pose = np.column_stack([shift(pose[:, :2], fix), pose[:, 2] + fix[2]])
    grid, origin = draw(drive, pose, RESOLUTION)
    return grid, remove_cars(grid, RESOLUTION, origin, read_bays()), origin, fix


def remove_cars(grid, resolution, origin, bays):
    """Set occupied cells inside the bays to free and everything outside the building to unknown.

    bays: rows of x, y, heading.
    """
    out = grid.copy()
    for axis, size in enumerate(BUILDING):
        place = (np.arange(grid.shape[1 - axis]) + .5) * resolution + origin[axis]
        outside = np.abs(place) > size / 2
        out[(slice(None), outside) if axis == 0 else outside] = UNKNOWN
    cells = np.argwhere(grid == OCCUPIED)
    xy = (cells[:, ::-1] + .5) * resolution + origin
    inside = np.zeros(len(cells), bool)
    for x, y, a in bays:
        d = xy - (x, y)
        inside |= ((np.abs(d @ (cos(a), sin(a))) < ERASE[0] / 2) & (np.abs(d @ (-sin(a), cos(a))) < ERASE[1] / 2))
    out[tuple(cells[inside].T)] = FREE
    return out


def read_bays(path=ROOT / 'data/bays.csv'):
    with open(path, newline='') as f:
        return [(float(b['x_m']), float(b['y_m']), radians(float(b['yaw_deg']))) for b in csv.DictReader(f)]


def write_map(name, grid, resolution, origin):
    """NAME.png and NAME.yaml, and NAME_amcl.yaml for AMCL. PNG so that VS Code and GitHub can show it.

    AMCL takes the corner of a cell for its middle, which would put the robot half a cell (25 mm) too far
    left and down. NAME_amcl.yaml is the same picture moved by half a cell to cancel that.
    """
    name = Path(name)
    name.parent.mkdir(parents=True, exist_ok=True)
    grey = np.full(grid.shape, SHADES[UNKNOWN], np.uint8)
    for value in (FREE, OCCUPIED):
        grey[grid == value] = SHADES[value]
    h, w = grey.shape
    rows = np.hstack([np.zeros((h, 1), np.uint8), grey[::-1]])      # picture rows run from the top down

    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))

    name.with_suffix('.png').write_bytes(
        b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
        + chunk(b'IDAT', zlib.compress(rows.tobytes(), 9)) + chunk(b'IEND', b''))
    for ending, move in (('.yaml', 0), ('_amcl.yaml', resolution / 2)):
        name.with_name(name.name + ending).write_text(
            f'image: {name.name}.png\nmode: trinary\nresolution: {resolution:.3f}\n'
            f'origin: [{origin[0] + move:.3f}, {origin[1] + move:.3f}, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def main():
    name = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / 'maps/car_park')
    if not DRIVE.exists():
        sys.exit(f'{DRIVE} not found. Drive around with "bash start.sh drive mapping" first.')
    drive = Drive.load(DRIVE)
    print(f'{len(drive.points)} scans, please wait about a minute')
    _, grid, origin, fix = build(drive)
    write_map(name, grid, RESOLUTION, origin)
    print(f'Turned by {degrees(fix[2]):+.2f} deg and moved by {fix[0]:+.2f}, {fix[1]:+.2f} m to fit the outer walls')
    print(f'Saved {name}.png and {name}.yaml')


if __name__ == '__main__':
    main()
