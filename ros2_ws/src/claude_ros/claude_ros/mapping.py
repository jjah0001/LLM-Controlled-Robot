"""A floor map from the LiDAR, the way a robot vacuum builds one (pure numpy, no ROS).

The map is an occupancy grid in log-odds: every scan marks the cells its beams pass through
as more likely free, and the cells they end in as more likely occupied. The robot's own sense
of motion (``/odom`` from the motion controller) is rough, because the wheels have no encoders,
so each scan is first matched against the map built so far (a small search over position and
heading around the odometry's guess) and placed where it fits best. ``correction`` is the
offset between the odometry frame and the map frame that this keeps up to date.

Frames: x forward / east, y left / north, angles counter-clockwise, as in perception.py. The
map frame starts where the robot started, facing +x.
"""
from __future__ import annotations

import math
import os
import struct
import zlib
from dataclasses import dataclass

import numpy as np

UNKNOWN = -1


@dataclass(frozen=True)
class Pose:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def compose(self, other: 'Pose') -> 'Pose':
        """This pose followed by ``other`` expressed in this pose's frame."""
        c, s = math.cos(self.theta), math.sin(self.theta)
        return Pose(self.x + c * other.x - s * other.y, self.y + s * other.x + c * other.y,
                    wrap(self.theta + other.theta))

    def inverse(self) -> 'Pose':
        c, s = math.cos(self.theta), math.sin(self.theta)
        return Pose(-c * self.x - s * self.y, s * self.x - c * self.y, wrap(-self.theta))

    def distance(self, other: 'Pose') -> float:
        return math.hypot(self.x - other.x, self.y - other.y)


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class MapSettings:
    resolution: float = 0.05        # m per cell
    size_m: float = 30.0            # the map covers size_m x size_m, centred on the start
    max_range_m: float = 6.0        # beams are used up to this range
    hit: float = 0.85               # log-odds added to a cell a beam ends in
    miss: float = -0.4              # log-odds added to a cell a beam passes through
    clamp_low: float = -2.0         # log-odds limits, so the map can still change its mind
    clamp_high: float = 3.5
    max_beams: int = 360            # beams used per scan (evenly thinned)
    match_beams: int = 150          # beams used for scan matching
    match_xy_m: float = 0.10        # scan matching searches +/- this far ...
    match_xy_step_m: float = 0.025
    match_theta_deg: float = 6.0    # ... and +/- this many degrees around the odometry's guess
    match_theta_step_deg: float = 1.5
    match_min_cells: int = 40       # occupied cells in the map before matching starts
    match_min_fit: float = 0.25     # mean fit of the best match, 0-1, needed to trust it


class OccupancyMap:
    """Log-odds occupancy grid with scan insertion and scan-to-map matching."""

    def __init__(self, settings: MapSettings | None = None):
        self.s = settings or MapSettings()
        self.n = int(round(self.s.size_m / self.s.resolution))
        self.origin = (-self.n * self.s.resolution / 2.0, -self.n * self.s.resolution / 2.0)
        self.reset()

    def reset(self):
        self.logodds = np.zeros((self.n, self.n), dtype=np.float32)   # [row = y, col = x]
        self.version = 0
        self._field = None
        self._field_version = -1

    # ── Coordinates ───────────────────────────────────────────────────────────

    def cells(self, x, y):
        """World coordinates -> (col, row, inside) integer cell indices."""
        res = self.s.resolution
        col = np.floor((np.asarray(x) - self.origin[0]) / res).astype(np.int64)
        row = np.floor((np.asarray(y) - self.origin[1]) / res).astype(np.int64)
        inside = (col >= 0) & (col < self.n) & (row >= 0) & (row < self.n)
        return col, row, inside

    def _beams(self, angles, ranges, limit: int):
        """Valid returns within max range, thinned evenly to at most ``limit`` beams."""
        a = np.asarray(angles, dtype=np.float64)
        r = np.asarray(ranges, dtype=np.float64)
        keep = np.isfinite(r) & (r > 0.0) & (r <= self.s.max_range_m)
        a, r = a[keep], r[keep]
        if a.size > limit:
            idx = np.linspace(0, a.size - 1, limit).astype(np.int64)
            a, r = a[idx], r[idx]
        return a, r

    @staticmethod
    def endpoints(pose: Pose, angles, ranges):
        """Beam end points in the world frame, as (x, y) arrays."""
        a = np.asarray(angles, dtype=np.float64) + pose.theta
        r = np.asarray(ranges, dtype=np.float64)
        return pose.x + r * np.cos(a), pose.y + r * np.sin(a)

    # ── Building the map ──────────────────────────────────────────────────────

    def integrate(self, pose: Pose, angles, ranges):
        """Add one scan taken at ``pose`` (angles in the robot frame, ranges in m)."""
        a, r = self._beams(angles, ranges, self.s.max_beams)
        if a.size == 0:
            return
        res = self.s.resolution
        # Free space: points every half cell along each beam, stopping a cell short of its end.
        steps = np.arange(0.0, self.s.max_range_m, res * 0.5)
        along = steps[None, :] < (r[:, None] - res)
        world = a[:, None] + pose.theta
        fx = pose.x + steps[None, :] * np.cos(world)
        fy = pose.y + steps[None, :] * np.sin(world)
        col, row, inside = self.cells(fx[along], fy[along])
        free = np.unique(row[inside] * self.n + col[inside])
        hx, hy = self.endpoints(pose, a, r)
        col, row, inside = self.cells(hx, hy)
        hit = np.unique(row[inside] * self.n + col[inside])
        free = np.setdiff1d(free, hit, assume_unique=True)
        flat = self.logodds.reshape(-1)
        flat[free] += self.s.miss
        flat[hit] += self.s.hit
        np.clip(flat, self.s.clamp_low, self.s.clamp_high, out=flat)
        self.version += 1

    def occupied_count(self) -> int:
        return int(np.count_nonzero(self.logodds > 1.0))

    # ── Scan matching ─────────────────────────────────────────────────────────

    def likelihood(self) -> np.ndarray:
        """How well a beam ending in each cell fits the map: 1 on a wall, fading over 3 cells.

        Only the part of the map around the walls seen so far is recomputed, which keeps it
        quick on a Raspberry Pi however big the map is.
        """
        if self._field_version == self.version and self._field is not None:
            return self._field
        if self._field is None or self._field.shape != self.logodds.shape:
            self._field = np.zeros_like(self.logodds)
        occ_full = self.logodds > 1.0
        rows = np.flatnonzero(occ_full.any(axis=1))
        cols = np.flatnonzero(occ_full.any(axis=0))
        self._field[:] = 0.0
        if rows.size:
            pad = 4
            r0, r1 = max(0, rows[0] - pad), min(self.n, rows[-1] + 1 + pad)
            c0, c1 = max(0, cols[0] - pad), min(self.n, cols[-1] + 1 + pad)
            occ = occ_full[r0:r1, c0:c1].astype(np.float32)
            field = occ.copy()
            ring = occ
            for weight in (0.7, 0.4, 0.15):
                ring = _dilate(ring)
                np.maximum(field, weight * ring, out=field)
            self._field[r0:r1, c0:c1] = field
        self._field_version = self.version
        return self._field

    def fit(self, pose: Pose, angles, ranges) -> float:
        """Mean likelihood of the scan's end points at ``pose``, 0 (no fit) to 1."""
        a, r = self._beams(angles, ranges, self.s.match_beams)
        if a.size == 0:
            return 0.0
        x, y = self.endpoints(pose, a, r)
        return float(self._sample(x, y).mean())

    def match(self, guess: Pose, angles, ranges):
        """Where the scan fits the map best, near ``guess``.

        Returns (pose, fit). ``pose`` is ``guess`` itself while the map is too empty to match
        against, or when no candidate fits well enough to trust.
        """
        s = self.s
        a, r = self._beams(angles, ranges, s.match_beams)
        if a.size < 10 or self.occupied_count() < s.match_min_cells:
            return guess, 0.0
        best = self._search(guess, a, r, s.match_xy_m, s.match_xy_step_m,
                            math.radians(s.match_theta_deg), math.radians(s.match_theta_step_deg),
                            fine=False)
        # Then a finer search around the best coarse candidate.
        best = self._search(best[0], a, r, s.match_xy_step_m, s.match_xy_step_m / 2.0,
                            math.radians(s.match_theta_step_deg),
                            math.radians(s.match_theta_step_deg) / 2.0)
        pose, fit = best
        if fit < s.match_min_fit:
            return guess, fit
        return pose, fit

    def _sample(self, x, y):
        """The likelihood field at world points, interpolated between cell centres (0 outside)."""
        field = self.likelihood()
        res = self.s.resolution
        fx = (np.asarray(x) - self.origin[0]) / res - 0.5
        fy = (np.asarray(y) - self.origin[1]) / res - 0.5
        c0, r0 = np.floor(fx).astype(np.int64), np.floor(fy).astype(np.int64)
        tx, ty = fx - c0, fy - r0
        inside = (c0 >= 0) & (c0 < self.n - 1) & (r0 >= 0) & (r0 < self.n - 1)
        c0, r0 = np.clip(c0, 0, self.n - 2), np.clip(r0, 0, self.n - 2)
        v = ((1 - tx) * (1 - ty) * field[r0, c0] + tx * (1 - ty) * field[r0, c0 + 1]
             + (1 - tx) * ty * field[r0 + 1, c0] + tx * ty * field[r0 + 1, c0 + 1])
        return np.where(inside, v, 0.0)

    def _nearest(self, x, y):
        """The likelihood field at world points, from the cell each falls in (0 outside)."""
        field = self.likelihood()
        col, row, inside = self.cells(x, y)
        return np.where(inside, field[np.clip(row, 0, self.n - 1),
                                      np.clip(col, 0, self.n - 1)], 0.0)

    def _search(self, centre: Pose, a, r, xy, xy_step, th, th_step, fine=True):
        offsets = np.arange(-xy, xy + 1e-9, xy_step)
        thetas = centre.theta + np.arange(-th, th + 1e-9, th_step)
        dx, dy = np.meshgrid(offsets, offsets, indexing='ij')
        dx, dy = dx.reshape(-1), dy.reshape(-1)
        ang = thetas[:, None] + a[None, :]                              # (T, P)
        px = r[None, :] * np.cos(ang)
        py = r[None, :] * np.sin(ang)
        x = centre.x + dx[None, :, None] + px[:, None, :]              # (T, XY, P)
        y = centre.y + dy[None, :, None] + py[:, None, :]
        vals = self._sample(x, y) if fine else self._nearest(x, y)
        score = vals.mean(axis=2)                                       # (T, XY)
        # A slight preference for the guess, so a featureless wall doesn't let it slide.
        score -= 0.02 * (np.hypot(dx, dy)[None, :] / max(xy, 1e-6)
                         + np.abs(thetas - centre.theta)[:, None] / max(th, 1e-6))
        t, k = np.unravel_index(int(np.argmax(score)), score.shape)
        pose = Pose(centre.x + float(dx[k]), centre.y + float(dy[k]), wrap(float(thetas[t])))
        return pose, float(vals[t, k].mean())

    # ── Output ────────────────────────────────────────────────────────────────

    def occupancy(self, margin_m: float = 1.0):
        """The known part of the map as ROS OccupancyGrid values.

        Returns (grid, origin_x, origin_y): ``grid`` is int8 [row = y, col = x] with -1 for
        unknown and 0-100 for the probability of being occupied, cropped to the cells seen so
        far plus ``margin_m``. Before anything is seen it is a small unknown square.
        """
        known = np.abs(self.logodds) > 0.05
        rows = np.flatnonzero(known.any(axis=1))
        cols = np.flatnonzero(known.any(axis=0))
        m = int(round(margin_m / self.s.resolution))
        if rows.size == 0:
            c = self.n // 2
            r0, r1, c0, c1 = c - m, c + m, c - m, c + m
        else:
            r0, r1 = max(0, rows[0] - m), min(self.n, rows[-1] + 1 + m)
            c0, c1 = max(0, cols[0] - m), min(self.n, cols[-1] + 1 + m)
        crop = self.logodds[r0:r1, c0:c1]
        prob = 1.0 - 1.0 / (1.0 + np.exp(crop))
        grid = np.round(prob * 100.0).astype(np.int8)
        grid[np.abs(crop) <= 0.05] = UNKNOWN
        res = self.s.resolution
        return grid, self.origin[0] + c0 * res, self.origin[1] + r0 * res


def _dilate(a: np.ndarray) -> np.ndarray:
    """3x3 maximum filter (one cell in every direction), without scipy."""
    out = a.copy()
    np.maximum(out[1:, :], a[:-1, :], out=out[1:, :])
    np.maximum(out[:-1, :], a[1:, :], out=out[:-1, :])
    b = out.copy()
    np.maximum(out[:, 1:], b[:, :-1], out=out[:, 1:])
    np.maximum(out[:, :-1], b[:, 1:], out=out[:, :-1])
    return out


# ── Files and pictures ────────────────────────────────────────────────────────


def save_map(base_path: str, grid: np.ndarray, resolution: float, origin) -> tuple[str, str]:
    """Write ``grid`` (OccupancyGrid values) as base_path.pgm + base_path.yaml.

    This is the ROS map_server format, so ``ros2 run nav2_map_server map_server`` and RViz can
    load it. Returns the two paths.
    """
    base_path = os.path.expanduser(base_path)
    os.makedirs(os.path.dirname(base_path) or '.', exist_ok=True)
    img = np.full(grid.shape, 205, dtype=np.uint8)          # unknown: grey
    img[(grid >= 0) & (grid < 25)] = 254                    # free: white
    img[grid >= 65] = 0                                     # occupied: black
    img = img[::-1]                                         # image rows run top (max y) down
    pgm, yml = base_path + '.pgm', base_path + '.yaml'
    with open(pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())
    with open(yml, 'w') as f:
        f.write(f'image: {os.path.basename(pgm)}\nmode: trinary\nresolution: {resolution}\n'
                f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return pgm, yml


# Colours for the dashboard picture: unknown (see-through), free floor, maybe-wall, wall.
MAP_PALETTE = ((0, 0, 0, 0), (36, 74, 117, 255), (60, 96, 140, 255), (156, 201, 255, 255))


def grid_to_png(grid: np.ndarray, palette=MAP_PALETTE) -> bytes:
    """OccupancyGrid values -> an indexed PNG, row 0 at the top (flip it to draw y up)."""
    idx = np.zeros(grid.shape, dtype=np.uint8)
    idx[(grid >= 0) & (grid < 35)] = 1
    idx[(grid >= 35) & (grid < 65)] = 2
    idx[grid >= 65] = 3
    return png_indexed(idx, palette)


def png_indexed(idx: np.ndarray, palette) -> bytes:
    """Encode a uint8 array of palette indices as a PNG (colour type 3), standard library only."""
    h, w = idx.shape

    def chunk(kind: bytes, data: bytes) -> bytes:
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data) & 0xFFFFFFFF))

    raw = np.zeros((h, w + 1), dtype=np.uint8)              # filter byte 0 on every row
    raw[:, 1:] = idx
    plte = b''.join(bytes(c[:3]) for c in palette)
    trns = bytes(c[3] if len(c) > 3 else 255 for c in palette)
    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 3, 0, 0, 0))
            + chunk(b'PLTE', plte) + chunk(b'tRNS', trns)
            + chunk(b'IDAT', zlib.compress(raw.tobytes(), 6))
            + chunk(b'IEND', b''))
