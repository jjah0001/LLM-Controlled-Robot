import math

import numpy as np

from claude_ros import perception as pc
from claude_ros.stall import StallBoost

# A 4 x 3 m room with a box in it.
ROOM = np.array([[-1.5, -1.2, 2.5, -1.2], [2.5, -1.2, 2.5, 1.8], [2.5, 1.8, -1.5, 1.8],
                 [-1.5, 1.8, -1.5, -1.2], [0.8, 0.5, 1.2, 0.5], [1.2, 0.5, 1.2, 0.9]])
CORRIDOR = np.array([[-20.0, -0.6, 20.0, -0.6], [-20.0, 0.6, 20.0, 0.6]])


def scan(x, y, yaw, walls=ROOM, n=450, noise=0.01, seed=0):
    """(angles, ranges) seen from (x, y) facing yaw, with fresh sensor noise per seed."""
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    dx, dy = np.cos(ang + yaw)[:, None], np.sin(ang + yaw)[:, None]
    ex, ey = (walls[:, 2] - walls[:, 0])[None], (walls[:, 3] - walls[:, 1])[None]
    wx, wy = (walls[:, 0] - x)[None], (walls[:, 1] - y)[None]
    det = ex * dy - dx * ey
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (ex * wy - wx * ey) / det
        s = (dx * wy - dy * wx) / det
    t = np.where((np.abs(det) > 1e-9) & (t > 0) & (s >= 0) & (s <= 1), t, np.inf)
    r = t.min(axis=1)
    keep = np.isfinite(r)
    return ang[keep], r[keep] + np.random.default_rng(seed).normal(0.0, noise, keep.sum())


def key(x=0.0, y=0.0, yaw=0.0, walls=ROOM):
    return pc.range_profile(*scan(x, y, yaw, walls, seed=1))


# ── perception.moved_since ──

def clearance(x, walls=ROOM):
    """Distance from a bumper 0.1 m ahead of (x, 0) to the wall ahead, like corridor_clearance."""
    ahead = [w[0] for w in walls if w[0] == w[2] and w[0] > x and min(w[1], w[3]) < 0 < max(
        w[1], w[3])]
    return min(ahead) - x - 0.1 if ahead else None


def moved(x, yaw_deg=0.0, walls=ROOM, seed=2, **kw):
    kw.setdefault('clearance_then', clearance(0.0, walls))
    kw.setdefault('clearance_now', clearance(x, walls))
    ang, rng = scan(x, 0.0, math.radians(yaw_deg), walls, seed=seed)
    return pc.moved_since(key(walls=walls), ang, rng, **kw)


def test_standing_still_is_not_moving_despite_sensor_noise():
    for seed in range(2, 7):
        assert moved(0.0, seed=seed) is False


def test_driving_forward_or_back_is_moving():
    for dist in (0.03, 0.1, 0.25, -0.05, -0.2, 0.7):
        assert moved(dist) is True, dist


def test_turning_is_moving():
    for deg in (4.0, -10.0, 30.0):
        assert moved(0.0, deg) is True
        assert moved(0.0, deg, turning_only=True) is True


def test_a_turn_on_the_spot_that_didnt_turn_is_a_stall_even_with_nothing_ahead():
    assert moved(0.0, clearance_then=None, clearance_now=None, turning_only=True) is False


def test_driving_down_a_bare_corridor_is_never_mistaken_for_a_stall():
    # Its walls look the same all along it, and nothing is ahead within range.
    for dist in (0.0, 0.05, 0.15, 0.3, -0.1):
        for seed in (2, 3, 4):
            assert moved(dist, walls=CORRIDOR, seed=seed) is None


def test_stuck_in_a_corridor_with_a_wall_ahead_is_a_stall():
    walls = np.vstack([CORRIDOR, [[3.0, -0.6, 3.0, 0.6]]])
    assert moved(0.0, walls=walls) is False
    assert moved(0.1, walls=walls) is True


def test_far_away_or_missing_clearance_cant_tell():
    assert moved(0.0, clearance_then=6.0, clearance_now=6.0) in (None, False)
    assert moved(0.0, walls=CORRIDOR, clearance_then=6.0, clearance_now=6.0) is None
    assert moved(0.0, walls=CORRIDOR, clearance_then=None, clearance_now=1.0) is None


def test_no_returns_cant_tell():
    assert pc.moved_since(key(), np.array([]), np.array([]), 1.0, 1.0) is None


# ── StallBoost ──

def test_power_rises_step_by_step_then_reports_stuck():
    b = StallBoost(step_pct=10.0, max_pct=30.0)
    assert [b.update(False, 1.5) for _ in range(4)] == ['boost', 'boost', 'boost', 'stuck']
    assert b.boost_pct == 30.0
    assert b.update(False, 1.5) == 'stuck'                 # stays at the cap


def test_unknown_changes_nothing():
    b = StallBoost()
    assert b.update(None, 1.5) is None and b.boost_pct == 0.0
    b.update(False, 1.5)
    assert b.update(None, 1.5) is None and b.boost_pct == 10.0


def test_boost_eases_off_after_driving_freely():
    b = StallBoost(step_pct=10.0, ease_after_s=6.0, ease_pct=5.0)
    b.update(False, 1.5)
    b.update(False, 1.5)
    assert b.boost_pct == 20.0
    events = [b.update(True, 1.5) for _ in range(4)]
    assert events == [None, None, None, 'ease'] and b.boost_pct == 15.0
    assert [b.update(True, 1.5) for _ in range(4)][-1] == 'ease' and b.boost_pct == 10.0


def test_a_new_stall_restarts_the_free_driving_count():
    b = StallBoost(step_pct=10.0, ease_after_s=6.0)
    b.update(False, 1.5)
    for _ in range(3):
        b.update(True, 1.5)
    b.update(False, 1.5)                                   # stalled again: 20 %
    assert [b.update(True, 1.5) for _ in range(3)] == [None, None, None]
    assert b.boost_pct == 20.0


def test_no_boost_means_nothing_to_ease():
    b = StallBoost(ease_after_s=1.0)
    assert [b.update(True, 1.5) for _ in range(5)] == [None] * 5


def test_reset():
    b = StallBoost()
    b.update(False, 1.5)
    b.reset()
    assert b.boost_pct == 0.0
