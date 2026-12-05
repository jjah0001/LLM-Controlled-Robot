import math
import struct
import zlib

import numpy as np
import pytest

from claude_ros.mapping import (OccupancyMap, MapSettings, Pose, grid_to_png, save_map,
                                UNKNOWN)

# A 4 m x 3 m room with a 0.4 m box in it, start at the origin. Walls as line segments.
ROOM = [((-1.5, -1.0), (2.5, -1.0)), ((2.5, -1.0), (2.5, 2.0)), ((2.5, 2.0), (-1.5, 2.0)),
        ((-1.5, 2.0), (-1.5, -1.0)),
        ((1.0, 0.8), (1.4, 0.8)), ((1.4, 0.8), (1.4, 1.2)), ((1.4, 1.2), (1.0, 1.2)),
        ((1.0, 1.2), (1.0, 0.8))]
# Real walls don't line up with the 5 cm cells: shift the room off the cell boundaries.
ROOM = [((x1 + 0.013, y1 + 0.021), (x2 + 0.013, y2 + 0.021)) for (x1, y1), (x2, y2) in ROOM]


def simulate_scan(pose: Pose, beams=400):
    """Ranges seen from ``pose``; angles in the robot frame."""
    angles = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    ranges = np.full(beams, np.inf)
    for i, a in enumerate(angles):
        dx, dy = math.cos(a + pose.theta), math.sin(a + pose.theta)
        for (x1, y1), (x2, y2) in ROOM:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - pose.x) * ey - (y1 - pose.y) * ex) / den
            u = ((x1 - pose.x) * dy - (y1 - pose.y) * dx) / den
            if t > 0 and 0 <= u <= 1:
                ranges[i] = min(ranges[i], t)
    return angles, ranges


def built_map(poses=(Pose(), Pose(0.5, 0.3, 0.4), Pose(-0.5, 0.8, -1.0))):
    m = OccupancyMap(MapSettings(size_m=10.0))
    for p in poses:
        for _ in range(3):
            m.integrate(p, *simulate_scan(p))
    return m


def cell_value(grid, ox, oy, res, x, y):
    return grid[int((y - oy) / res), int((x - ox) / res)]


def near_max(grid, ox, oy, res, x, y):
    """Highest value in the 3x3 cells around (x, y): a wall can fall on a cell boundary."""
    r, c = int((y - oy) / res), int((x - ox) / res)
    return grid[r - 1:r + 2, c - 1:c + 2].max()


def test_pose_compose_and_inverse():
    a, b = Pose(1.0, 2.0, 0.5), Pose(-0.3, 0.4, -1.2)
    back = a.compose(b).compose(b.inverse())
    assert back.x == pytest.approx(a.x) and back.y == pytest.approx(a.y)
    assert back.theta == pytest.approx(a.theta)
    ident = a.compose(a.inverse())
    assert ident.x == pytest.approx(0.0, abs=1e-9) and ident.theta == pytest.approx(0.0)


def test_walls_occupied_floor_free_outside_unknown():
    m = built_map()
    grid, ox, oy = m.occupancy()
    res = m.s.resolution
    assert near_max(grid, ox, oy, res, 2.5, 0.5) >= 65          # east wall
    assert near_max(grid, ox, oy, res, 0.5, -1.0) >= 65         # south wall
    assert 0 <= cell_value(grid, ox, oy, res, 0.0, 0.5) < 25       # open floor
    assert 0 <= cell_value(grid, ox, oy, res, 2.0, -0.5) < 25
    assert cell_value(grid, ox, oy, res, 1.2, 1.0) == UNKNOWN      # inside the box
    # Cropped to what was seen, plus a margin: much smaller than the whole 10 m map.
    assert grid.shape[0] < 120 and grid.shape[1] < 140
    assert ox < -1.5 and oy < -1.0


def test_matching_corrects_a_bad_odometry_guess():
    m = built_map()
    truth = Pose(0.8, 0.2, 0.3)
    scan = simulate_scan(truth)
    guess = Pose(0.88, 0.14, 0.3 + math.radians(4.0))     # odometry off by 10 cm and 4 deg
    pose, fit = m.match(guess, *scan)
    assert fit > 0.5
    assert pose.distance(truth) < 0.03
    assert abs(math.degrees(pose.theta - truth.theta)) < 1.5
    assert m.fit(pose, *scan) > m.fit(guess, *scan)


def test_no_matching_until_the_map_has_walls():
    m = OccupancyMap(MapSettings(size_m=10.0))
    guess = Pose(0.1, 0.0, 0.0)
    pose, fit = m.match(guess, *simulate_scan(Pose()))
    assert pose == guess and fit == 0.0


def test_match_keeps_guess_when_nothing_fits():
    m = built_map()
    angles = np.linspace(-math.pi, math.pi, 200, endpoint=False)
    ranges = np.full(200, 0.3)                       # a small round room that isn't on the map
    guess = Pose(0.2, 0.1, 0.0)
    pose, _ = m.match(guess, angles, ranges)
    assert pose == guess


def test_reset_forgets():
    m = built_map()
    assert m.occupied_count() > 0
    m.reset()
    assert m.occupied_count() == 0
    grid, _, _ = m.occupancy()
    assert (grid == UNKNOWN).all()


def test_save_map_writes_map_server_files(tmp_path):
    grid = np.array([[-1, 0], [100, 50]], dtype=np.int8)
    pgm, yml = save_map(str(tmp_path / 'maps' / 'room'), grid, 0.05, (-1.0, -2.0))
    data = open(pgm, 'rb').read()
    assert data.startswith(b'P5\n2 2\n255\n')
    pixels = data[-4:]
    assert list(pixels) == [0, 205, 205, 254]          # top row is the map's last row (max y)
    text = open(yml).read()
    assert 'image: room.pgm' in text and 'origin: [-1.000, -2.000, 0.0]' in text


def test_png_is_valid():
    grid = np.array([[-1, 0, 50], [100, 10, -1]], dtype=np.int8)
    png = grid_to_png(grid)
    assert png.startswith(b'\x89PNG\r\n\x1a\n')
    w, h, depth, ctype = struct.unpack('>IIBB', png[16:26])
    assert (w, h, depth, ctype) == (3, 2, 8, 3)
    start = png.index(b'IDAT') + 4
    length = struct.unpack('>I', png[start - 8:start - 4])[0]
    raw = zlib.decompress(png[start:start + length])
    assert list(raw) == [0, 0, 1, 2, 0, 3, 1, 0]       # filter byte, then palette indices
