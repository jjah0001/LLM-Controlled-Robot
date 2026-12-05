import numpy as np
import pytest

from claude_ros import dashboard as dash


def test_event_log_since_and_limit():
    log = dash.EventLog(maxlen=5)
    for i in range(7):
        log.add('say', f'line {i}')
    items = log.since(0)
    assert [i['text'] for i in items] == [f'line {i}' for i in range(2, 7)]   # oldest dropped
    assert [i['text'] for i in log.since(items[2]['id'])] == ['line 5', 'line 6']
    assert len(log.since(0, limit=2)) == 2
    assert log.add('you', 'x', motion='go')['motion'] == 'go'


def test_mission_text_is_tidied():
    assert dash.mission_from('  Find   a\nball ') == 'Find a ball'
    assert dash.mission_from(None) == ''
    assert len(dash.mission_from('x' * 1000)) == dash.MAX_MISSION_CHARS


def test_map_colours():
    grid = np.array([[-1, 0, 50, 100]], dtype=np.int8)
    argb = dash.grid_to_argb(grid)
    assert argb.dtype == np.uint32
    assert argb.tolist() == [[dash.UNKNOWN_ARGB, dash.FLOOR_ARGB, dash.MAYBE_ARGB,
                              dash.WALL_ARGB]]


def test_cloud_xy_reads_float32_points():
    pts = np.array([[1.0, 2.0, 0.0], [-0.5, 0.25, 0.0], [np.nan, 1.0, 0.0]], dtype='<f4')
    xy = dash.cloud_xy(pts.tobytes(), 3, 1, 12)
    assert xy.tolist() == [[1.0, 2.0], [-0.5, 0.25]]                       # NaN dropped
    assert dash.cloud_xy(b'', 0, 1, 12).shape == (0, 2)
    assert dash.cloud_xy(pts.tobytes()[:20], 3, 1, 12).shape == (0, 2)    # truncated


def test_fit_and_zoom():
    cx, cy, s = dash.fit_view((-2.0, -1.0), 8.0, 4.0, 800, 800)
    assert (cx, cy) == (2.0, 1.0)
    assert s == pytest.approx(0.9 * 100)                 # the wide side fills 90 %
    # Zooming keeps the point under the mouse in place.
    cx2, cy2, s2 = dash.zoom_about(0.0, 0.0, 50.0, 2.0, 4.0, 2.0)
    assert s2 == 100.0
    assert (4.0 - cx2) * s2 == pytest.approx((4.0 - 0.0) * 50.0)
    assert dash.clamp_scale(1e9) == 800.0


def test_scale_bar_is_round():
    assert dash.scale_bar_m(100.0) == 1.0          # 100 px per metre -> a 1 m bar
    assert dash.scale_bar_m(40.0) == 2.0
    assert dash.scale_bar_m(500.0) == 0.2


def test_words_for_readings():
    assert dash.metres(None) == '–'
    assert dash.metres('clear') == 'clear'
    assert dash.metres(1.234) == '1.23 m'
    assert dash.status_style('done')[0] == 'Done'
    assert dash.status_style('???')[0] == 'Robot not seen yet'
    assert dash.goal_text({}) == ''
    assert 'Turning +90°' in dash.goal_text(
        {'goal': {'kind': 'turn', 'asked_deg': 90, 'so_far_deg': 40, 'state': 'moving'}})
    assert 'drove +0.48 m (done)' in dash.goal_text(
        {'goal': None, 'last_goal': {'kind': 'drive', 'asked_m': 0.5, 'driven_m': 0.48,
                                     'result': 'done'}})
