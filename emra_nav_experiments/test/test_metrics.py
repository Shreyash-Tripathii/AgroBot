"""Every metric on synthetic data with a known answer."""
import math

import numpy as np
import pytest

from lib import geom, metrics, stats

BOX = np.array([[2.0, 0.0, 0.2, 0.2]])


def line(n=101, length=5.0):
    return np.c_[np.linspace(0, length, n), np.zeros(n)]


def test_straight_path_has_zero_curvature():
    m = metrics.path_metrics(line() + [0, 1.0], line() + [0, 1.0], BOX)
    assert m['kappa_max'] == pytest.approx(0, abs=1e-6) and m['bending'] == pytest.approx(0, abs=1e-9)
    assert m['length_m'] == pytest.approx(5.0, abs=1e-6) and m['hausdorff_m'] == pytest.approx(0, abs=1e-9) and m['valid']
    assert m['clear_min_m'] == pytest.approx(0.9, abs=0.01)


def test_circle_curvature_and_bending():
    a = np.linspace(0, math.pi, 200)
    arc = np.c_[2 * np.cos(a), 2 * np.sin(a)]                     # radius 2 m, length 2 pi
    k, ds = metrics.curvature(arc)
    assert np.median(k) == pytest.approx(0.5, rel=0.03)
    assert np.sum(k ** 2) * ds == pytest.approx(0.25 * (2 * math.pi - 0.25), rel=0.08)


def test_path_through_box_is_invalid_and_hausdorff():
    assert not metrics.path_metrics(line(), line(), BOX)['valid']
    assert metrics.hausdorff(line(), line() + [0, 0.3]) == pytest.approx(0.3, abs=0.01)


def test_pose_offset_gives_that_error():
    gt = np.zeros((50, 3))
    est = gt + [0.1, 0.0, math.radians(2)]
    e, h = metrics.pose_errors(est, gt)
    assert e == pytest.approx(0.1) and h == pytest.approx(2.0)
    assert np.isinf(metrics.pose_errors(gt * np.nan, gt)[0]).all()


def test_loc_metrics_first_correct_declared_false_confident():
    t = np.arange(0, 10, 0.1)
    gt = np.zeros((len(t), 3))
    est = np.where((t >= 3.0)[:, None], 0.02, 2.0) * np.ones((len(t), 3)) * [1, 0, 0]
    m = metrics.loc_metrics(t, est, gt, 3.2, 10.0)
    assert m['t_first_correct_s'] == pytest.approx(3.0) and m['success_10_5'] and not m['false_confident']
    wrong = metrics.loc_metrics(t, gt + [1.0, 0, 0], gt, 0.5, 10.0)
    assert wrong['false_confident'] and wrong['t_first_correct_s'] is None and not wrong['success_25_10']
    blink = np.where(((t >= 1.0) & (t < 1.5))[:, None], 0.0, 2.0) * np.ones((len(t), 3))
    assert metrics.loc_metrics(t, blink, gt, None, 10.0)['t_first_correct_s'] is None          # must hold 1 s


def test_amcl_declared_needs_three_in_a_row():
    good, bad = (0.1, 0.1, 0.01), (2.0, 0.1, 0.01)
    s = [(0, *good), (1, *good), (2, *bad), (3, *good), (4, *good), (5, *good)]
    assert metrics.amcl_declared(s) == 5
    assert metrics.amcl_declared(s[:4]) is None


def nav_track(w=lambda t: 0.0, y=1.0, v=0.26, T=10.0):
    t = np.arange(0, T, 0.05)
    return np.array([(ti, v * ti, y, 0.0, v * ti, y, 0.0, v, w(ti)) for ti in t])


def test_nav_metrics_straight_run():
    m = metrics.nav_metrics(nav_track(), BOX, True, 10.0, 90.0)
    assert m['success'] and not m['collision'] and m['exec_len_m'] == pytest.approx(0.26 * 9.95)
    assert m['mean_abs_w'] == pytest.approx(0) and m['jerk_rms'] == pytest.approx(0) and m['osc_per_m'] == 0
    assert m['clear_min_m'] == pytest.approx(1.0 - 0.1 - geom.FOOT_W / 2, abs=1e-3)


def test_nav_metrics_collision_timeout_and_obstacle():
    assert metrics.nav_metrics(nav_track(y=0.0), BOX, True, 10.0, 90.0)['collision']
    m = metrics.nav_metrics(nav_track(), BOX, True, 95.0, 90.0)
    assert m['timeout'] and not m['success'] and m['ttg_s'] is None
    tr = nav_track()
    ob = np.tile([1.0, 1.0 + geom.FOOT_W / 2 + 0.175 + 0.05, 0.175], (len(tr), 1))
    o = metrics.nav_metrics(tr, BOX, True, 10.0, 90.0, ob)
    assert o['dmin_obstacle_m'] == pytest.approx(0.05, abs=0.01) and not o['collision']


def test_jerk_oscillation_and_cycles():
    t = np.arange(0, 10, 0.05)
    assert metrics.angular_jerk_rms(t, 0.5 * np.sin(2 * t)) == pytest.approx(0.5 * 4 / math.sqrt(2), rel=0.05)
    assert metrics.oscillations_per_m([0.2, -0.2, 0.2, 0.01, -0.2], 2.0) == pytest.approx(1.5)
    c = metrics.cycle_stats([10] * 98 + [60, 70], 20.0)
    assert c['overrun_pct'] == pytest.approx(2.0) and c['cycle_ms_max'] == 70


def test_tracking_rpe_and_kidnap():
    t = np.arange(0, 30, 0.1)
    x = np.clip(t - 20, 0, None) * 0.2
    gt = np.c_[x, x * 0, x * 0]
    m = metrics.tracking_metrics(t, gt + [0.05, 0, 0], gt, 20.0)
    assert m['ate_rmse_m'] == pytest.approx(0.05) and m['err_stationary_m'] == pytest.approx(0.05) and m['rpe_1m_m'] == pytest.approx(0, abs=1e-9)
    est = gt.copy()
    est[(t >= 5) & (t < 12), 0] += 2.0
    k = metrics.kidnap_metrics(t, est, gt, 5.0, 6.5, 60.0)
    assert k['detected'] and k['t_detect_s'] == pytest.approx(1.5) and k['t_recover_s'] == pytest.approx(7.0, abs=0.11)


def test_footprint_and_raycast():
    assert geom.footprint_gap([[2.0 - 0.1 - 0.1725 - 0.2, 0, 0]], BOX)[0] == pytest.approx(0.2)
    assert geom.footprint_gap([[2.0 - 0.1 - 0.1525 - 0.2, 0, math.pi / 2]], BOX)[0] == pytest.approx(0.2)
    r, a0, inc = geom.raycast((0, 0, 0), BOX, n=361)
    assert r[180] == pytest.approx(2.0 - 0.1 - geom.LIDAR_IN_BASE[0], abs=1e-3) and np.isinf(r[0])


def test_arena_variants_and_poses():
    a = geom.blocks_of('A')
    assert len(geom.blocks_of('A_unmapped')) == len(a) + 3
    assert (np.abs(geom.blocks_of('A_moved') - a).max(1) > 0.19).sum() > 3
    s = geom.sym_blocks()
    c = np.array([1.1, 1.25])
    rot = s.copy()
    rot[:, :2] = 2 * c - s[:, :2]
    assert all(np.abs(s[:, :2] - r[:2]).sum(1).min() < 1e-6 for r in rot)              # 180 degree symmetric
    for v in ('A', 'B', 'Sym'):
        p = geom.sample_poses(v, 30, 5)
        assert geom.dist_to_boxes(np.array(p)[:, :2], geom.blocks_of(v)).min() >= 0.30 - 0.04
        assert p == geom.sample_poses(v, 30, 5)
    m = geom.Map(geom.map_yaml_of('A'))
    assert m.occupied.any() and m.free.any()


def test_statistics():
    lo, hi = stats.wilson(8, 10)
    assert lo == pytest.approx(0.49, abs=0.01) and hi == pytest.approx(0.943, abs=0.005)
    assert stats.holm([0.01, 0.04, 0.03]) == pytest.approx([0.03, 0.06, 0.06])
    assert stats.rank_biserial([2, 3, 4], [1, 1, 1]) == 1.0
    blocks = {i: {'EMRA': i + 0.0, 'X': i + 1.0, 'Y': i + 2.0} for i in range(10)}
    rows = stats.paired_tests(blocks, ['EMRA', 'X', 'Y'], 'EMRA', 'm')
    assert rows[0]['test'] == 'friedman' and rows[0]['p'] < 0.001 and rows[1]['effect_size'] == -1.0 and rows[1]['p_holm'] < 0.01
    ok = {i: {'EMRA': True, 'X': i > 7} for i in range(10)}
    assert stats.success_tests(ok, ['EMRA', 'X'], 'EMRA', 's')[0]['p'] == pytest.approx(0.0078, abs=1e-3)
