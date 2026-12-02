"""Every number in the tables comes from these functions (unit tested in test/test_metrics.py)."""
import math

import numpy as np

from lib import geom

# thresholds of the localization blocks
TIGHT = (0.10, 5.0)       # m, deg
LOOSE = (0.25, 10.0)
HOLD_S = 1.0
AMCL_COV = (0.86, 0.36, 0.09)       # the robot's global_localizer thresholds (x, y, yaw)
AMCL_COV_N = 3


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def pose_errors(est, gt):
    """est, gt: N x 3 -> (position error m, heading error deg); rows without an estimate (NaN) give inf."""
    est, gt = np.atleast_2d(est).astype(float), np.atleast_2d(gt).astype(float)
    exy = np.hypot(est[:, 0] - gt[:, 0], est[:, 1] - gt[:, 1])
    eth = np.degrees(np.abs(wrap(est[:, 2] - gt[:, 2])))
    bad = np.isnan(exy) | np.isnan(eth)
    exy[bad], eth[bad] = np.inf, np.inf
    return exy, eth


def within(exy, eth, thr):
    return (exy < thr[0]) & (eth < thr[1])


def first_hold(t, ok, hold=HOLD_S):
    """First time from which `ok` stays true for `hold` seconds (None if never)."""
    start = None
    for ti, o in zip(t, ok):
        if not o:
            start = None
            continue
        if start is None:
            start = ti
        if ti - start >= hold - 1e-9:
            return float(start)
    return None


def amcl_declared(cov_samples):
    """cov_samples: [(t, cxx, cyy, ctt)] one per /amcl_pose message -> time of the 3rd consecutive message below the
    thresholds (None if never)."""
    n = 0
    for t, cx, cy, ct in cov_samples:
        n = n + 1 if (cx < AMCL_COV[0] and cy < AMCL_COV[1] and ct < AMCL_COV[2]) else 0
        if n >= AMCL_COV_N:
            return float(t)
    return None


def loc_metrics(t, est, gt, declared_t, cap):
    """Stationary / spinning global localization run. t starts at 0 = the moment the localizer was told to start."""
    t, est, gt = np.asarray(t, float), np.atleast_2d(est), np.atleast_2d(gt)
    keep = t <= cap + 1e-9
    t, est, gt = t[keep], est[keep], gt[keep]
    exy, eth = pose_errors(est, gt)
    first = first_hold(t, within(exy, eth, TIGHT))
    fin_xy, fin_th = (float(exy[-1]), float(eth[-1])) if len(t) else (math.inf, math.inf)
    if declared_t is not None and declared_t > cap:
        declared_t = None
    d = np.hypot(np.diff(gt[:, 0]), np.diff(gt[:, 1])) if len(gt) > 1 else np.array([])
    rot = np.abs(wrap(np.diff(gt[:, 2]))) if len(gt) > 1 else np.array([])
    ok10 = bool(fin_xy < TIGHT[0] and fin_th < TIGHT[1])
    ok25 = bool(fin_xy < LOOSE[0] and fin_th < LOOSE[1])
    return dict(t_first_correct_s=first, t_declared_s=declared_t,
                err_xy_m=fin_xy if math.isfinite(fin_xy) else None, err_yaw_deg=fin_th if math.isfinite(fin_th) else None,
                success_10_5=ok10, success_25_10=ok25,
                false_confident=bool(declared_t is not None and not ok25),
                travel_m=float(d.sum()), travel_rot_deg=float(np.degrees(rot.sum())))


def path_length(xy):
    xy = np.atleast_2d(xy)
    return float(np.hypot(*np.diff(xy[:, :2], axis=0).T).sum()) if len(xy) > 1 else 0.0


def angular_jerk_rms(t, w):
    """RMS of d2(omega)/dt2 (rad/s^3) from the commanded yaw rate resampled at 20 Hz."""
    t, w = np.asarray(t, float), np.asarray(w, float)
    if len(t) < 5 or t[-1] - t[0] < 0.2:
        return float('nan')
    u = np.arange(t[0], t[-1], 0.05)
    wu = np.interp(u, t, w)
    j = np.diff(wu, 2) / 0.05 ** 2
    return float(np.sqrt(np.mean(j ** 2)))


def oscillations_per_m(w, length, deadband=0.05):
    """Sign changes of the commanded yaw rate (ignoring |w| < deadband) per metre driven."""
    s = [1 if v > deadband else -1 for v in w if abs(v) > deadband]
    changes = sum(1 for a, b in zip(s[:-1], s[1:]) if a != b)
    return float(changes / length) if length > 0.05 else float('nan')


def cycle_stats(ms, frequency):
    ms = np.asarray(ms, float)
    if not len(ms):
        return dict(cycle_ms_med=None, cycle_ms_p95=None, cycle_ms_max=None, overrun_pct=None, cycles=0)
    return dict(cycle_ms_med=float(np.median(ms)), cycle_ms_p95=float(np.percentile(ms, 95)), cycle_ms_max=float(ms.max()),
                overrun_pct=float(100.0 * np.mean(ms > 1000.0 / frequency)), cycles=int(len(ms)))


def nav_metrics(track, blocks, status_ok, ttg, cap, obstacle=None):
    """track: N x 9 [t, gt_x, gt_y, gt_th, est_x, est_y, est_th, cmd_v, cmd_w]; obstacle: N x 3 (x, y, r; NaN = absent)."""
    a = np.atleast_2d(np.asarray(track, float))
    t, gt, v, w = a[:, 0], a[:, 1:4], a[:, 7], a[:, 8]
    gap = geom.footprint_gap(gt, blocks)
    contact = bool(gap.min() <= 0.0)
    out = dict()
    if obstacle is not None:
        ob = np.atleast_2d(np.asarray(obstacle, float))
        m = ~np.isnan(ob[:, 0])
        dmin = float(geom.circle_gap(gt[m], ob[m]).min()) if m.any() else float('nan')
        out.update(dmin_obstacle_m=dmin, obstacle_collision=bool(dmin <= 0.0), obstacle_seen=bool(m.any()))
        contact = contact or bool(m.any() and dmin <= 0.0)
    length = path_length(gt)
    dt = np.diff(t)
    rate = np.abs(wrap(np.diff(gt[:, 2]))) / np.maximum(dt, 1e-3)
    timed_out = ttg is None or ttg > cap
    out.update(success=bool(status_ok and not contact and not timed_out), collision=contact, timeout=bool(timed_out),
               ttg_s=None if timed_out or not status_ok else float(ttg), exec_len_m=length, clear_min_m=float(gap.min()),
               mean_abs_w=float(np.sum(rate * dt) / max(np.sum(dt), 1e-9)) if len(dt) else float('nan'),
               jerk_rms=angular_jerk_rms(t, w), osc_per_m=oscillations_per_m(w, length))
    return out


def tracking_metrics(t, est, gt, goal_t, v_cmd=None):
    """Localizer accuracy over a run. goal_t: time the goal was sent (before it the robot stands still)."""
    t, est, gt = np.asarray(t, float), np.atleast_2d(est), np.atleast_2d(gt)
    exy, eth = pose_errors(est, gt)
    m = np.isfinite(exy)
    if not m.any():
        return dict(ate_rmse_m=None, yaw_err_deg=None, rpe_1m_m=None, err_stationary_m=None, err_moving_m=None)
    speed = np.zeros(len(t))
    if len(t) > 1:
        d = np.hypot(np.diff(gt[:, 0]), np.diff(gt[:, 1])) / np.maximum(np.diff(t), 1e-3)
        speed[1:] = d
    still = m & (t < goal_t)
    moving = m & (t >= goal_t) & (speed > 0.02)
    f = lambda sel: float(exy[sel].mean()) if sel.any() else None
    return dict(ate_rmse_m=float(np.sqrt(np.mean(exy[m] ** 2))), yaw_err_deg=float(eth[m].mean()),
                rpe_1m_m=rpe(est[m], gt[m], 1.0), err_stationary_m=f(still), err_moving_m=f(moving))


def rpe(est, gt, delta=1.0):
    """Mean translational relative pose error over segments of `delta` metres of ground-truth travel."""
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(gt[:, :2], axis=0).T))])
    errs = []
    j = 0
    for i in range(len(s)):
        while j < len(s) and s[j] - s[i] < delta:
            j += 1
        if j >= len(s):
            break
        def rel(p):
            c, sn = math.cos(p[i, 2]), math.sin(p[i, 2])
            dx, dy = p[j, 0] - p[i, 0], p[j, 1] - p[i, 1]
            return np.array([c * dx + sn * dy, -sn * dx + c * dy])
        errs.append(float(np.linalg.norm(rel(est) - rel(gt))))
    return float(np.mean(errs)) if errs else None


def kidnap_metrics(t, est, gt, kidnap_t, detect_t, cap):
    t, est, gt = np.asarray(t, float), np.atleast_2d(est), np.atleast_2d(gt)
    exy, eth = pose_errors(est, gt)
    sel = (t > kidnap_t) & (t <= kidnap_t + cap)
    rec = first_hold(t[sel], within(exy[sel], eth[sel], TIGHT))
    det = detect_t is not None and kidnap_t <= detect_t <= kidnap_t + cap
    return dict(detected=bool(det), t_detect_s=float(detect_t - kidnap_t) if det else None,
                t_recover_s=float(rec - kidnap_t) if rec is not None else None, recover_success=rec is not None)


# ------------------------------------------------------------------ paths (smoother benchmark)
def resample(xy, ds=0.05):
    xy = np.atleast_2d(xy)[:, :2].astype(float)
    keep = np.concatenate([[True], np.hypot(*np.diff(xy, axis=0).T) > 1e-9])
    xy = xy[keep]
    if len(xy) < 2:
        return xy
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    n = max(1, int(round(s[-1] / ds)))
    u = np.linspace(0.0, s[-1], n + 1)
    return np.c_[np.interp(u, s, xy[:, 0]), np.interp(u, s, xy[:, 1])]


def curvature(xy, ds=0.05, window=2):
    """Curvature (1/m) at the interior samples of the path resampled at ds, heading taken over +-window samples
    (removes the staircase of grid planners equally for every smoother)."""
    p = resample(xy, ds)
    if len(p) < 2 * window + 3:
        return np.zeros(0), ds
    step = path_length(p) / (len(p) - 1)
    d = p[2 * window:] - p[:-2 * window]
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    return np.diff(h) / step, step


def hausdorff(a, b):
    a, b = resample(a), resample(b)
    d = np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(2))
    return float(max(d.min(1).max(), d.min(0).max()))


def path_metrics(path, input_path, blocks, kappa_max=2.0):
    p = resample(path)
    k, ds = curvature(path)
    d = np.diff(p, axis=0)
    th = np.arctan2(d[:, 1], d[:, 0])
    poses = np.c_[p[:-1], th]
    gap = geom.footprint_gap(poses, blocks)
    clear = geom.dist_to_boxes(p, blocks)
    return dict(valid=bool(gap.min() > 0.0), length_m=path_length(p), bending=float(np.sum(k ** 2) * ds),
                kappa_max=float(np.abs(k).max()) if len(k) else 0.0,
                pct_above_kappa=float(100.0 * np.mean(np.abs(k) > kappa_max)) if len(k) else 0.0,
                clear_min_m=float(clear.min()), clear_mean_m=float(clear.mean()), hausdorff_m=hausdorff(path, input_path))
