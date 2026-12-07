"""Tests of the ROS-free core: ray / row-plane geometry, SQLite registry, scanner state machine."""
import math

import numpy as np

from agrobot_vegetable_scanner.geometry import RowPlane, intersect_rows, pixel_ray, quat_to_matrix
from agrobot_vegetable_scanner.registry_db import CropRegistry
from agrobot_vegetable_scanner.scanner_logic import ADVANCE, IBVS, PEEK, SWEEP, CanopyScanner, Det, Params

CAM = (500.0, 500.0, 320.0, 240.0)
SIZE = (640, 480)


def test_pixel_ray_centre_and_offset():
    assert np.allclose(pixel_ray(320, 240, *CAM), [0, 0, 1])
    d = pixel_ray(820, 240, *CAM)                     # 500 px right = 45 degrees
    assert math.isclose(math.degrees(math.atan2(d[0], d[2])), 45.0, abs_tol=1e-9)


def test_quaternion_yaw():
    r = quat_to_matrix(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))   # +90 deg about z
    assert np.allclose(r @ [1, 0, 0], [0, 1, 0])


def test_ray_hits_nearest_valid_row_plane():
    left = RowPlane.from_dict("left", {"point": [0, 0.5, 0], "normal": [0, 1, 0], "z_range": [0, 1]})
    right = RowPlane.from_dict("right", {"point": [0, -0.5, 0], "normal": [0, -1, 0], "z_range": [0, 1]})
    o = np.array([1.0, 0.0, 0.4])
    hit = intersect_rows(o, np.array([0.0, 1.0, -0.2]) / math.hypot(1, 0.2), [left, right], 2.0)
    assert hit is not None and hit[1].name == "left"
    assert np.allclose(hit[0], [1.0, 0.5, 0.3])
    assert intersect_rows(o, np.array([0.0, 1.0, 0.0]), [left, right], 0.4) is None      # beyond d_max
    assert intersect_rows(o, np.array([0.0, 0.2, -1.0]) / math.hypot(0.2, 1), [left], 2.0) is None  # below z


def test_registry_merges_confirms_and_keeps_best_label(tmp_path):
    reg = CropRegistry(str(tmp_path / "r.db"), radius=0.12, confirm_count=3)
    r1, new1, best1 = reg.observe("capsicum", "unripe", 0.5, 1.0, 0.5, 0.3)
    r2, new2, best2 = reg.observe("capsicum", "ripe", 0.9, 1.05, 0.5, 0.3)
    r3, new3, best3 = reg.observe("capsicum", "turning", 0.6, 1.10, 0.5, 0.3)
    assert new1 and not new2 and not new3 and best1 and best2 and not best3
    assert r3.id == r1.id and r3.obs_count == 3 and r3.confirmed == 1
    assert math.isclose(r3.map_x, 1.05) and r3.maturity == "ripe" and r3.confidence == 0.9
    other, new4, _ = reg.observe("capsicum", "ripe", 0.7, 1.5, 0.5, 0.3)       # 0.4 m away: new record
    assert new4 and other.id != r1.id and other.confirmed == 0
    assert [r.id for r in reg.all(confirmed_only=True)] == [r1.id]
    assert reg.raw_observations == 4
    reg.close()
    assert CropRegistry(str(tmp_path / "r.db")).raw_observations == 4          # persisted


def test_registry_absorbs_weak_satellite_but_keeps_real_neighbours(tmp_path):
    reg = CropRegistry(str(tmp_path / "s.db"), radius=0.12, confirm_count=3)
    for _ in range(50):
        reg.observe("capsicum", "ripe", 0.85, 2.40, -0.5, 0.28, stamp=10.0)
    for _ in range(6):                                   # partial view, box centre biased 13 cm
        reg.observe("capsicum", "ripe", 0.75, 2.27, -0.5, 0.28, stamp=10.0)
    for _ in range(40):                                  # a real neighbour 16 cm away with many sightings
        reg.observe("capsicum", "ripe", 0.85, 2.56, -0.5, 0.28, stamp=10.0)
    reg.observe("capsicum", "ripe", 0.85, 2.72, -0.5, 0.28, stamp=14.0)   # a new fruit 16 cm away, just seen
    assert len(reg.all()) == 4
    assert reg.absorb_satellites(now=12.0) == []         # nothing has settled yet
    merged = reg.absorb_satellites(now=16.0)
    recs = reg.all()
    assert len(merged) == 1 and len(recs) == 3            # the fresh one is kept until it has settled
    big = max(recs, key=lambda r: r.obs_count)
    assert big.obs_count == 56 and math.isclose(big.map_x, (2.40 * 50 + 2.27 * 6) / 56)


# ---------------------------------------------------------------- scanner state machine on a simulated camera
class FakeCamera:
    """Target at a fixed direction: azimuth `az` (rad, same sense as yaw) and depression `el` (rad, + = below).
    The pixel follows the arm angles; detections arrive at `det_hz` with `latency` and can be dropped."""

    def __init__(self, az=1.30, el=0.45, point=(2.0, 0.5, 0.3)):
        self.az, self.el, self.point = az, el, point

    def project(self, joints):
        fx, fy, cx, cy = CAM
        return (cx + fx * math.tan(joints["yaw"] - self.az), cy + fy * math.tan(self.el - joints["wrist"]))


def run(scanner, cam, seconds, conf=lambda t: 0.9, det_hz=1.0, latency=0.5, drop=lambda k: False, joints=None,
        base_speed=0.0, travel_rate=0.0, start_t=0.0):
    """Integrate the commanded joint velocities; returns (outputs, joints, history of |pixel error|)."""
    joints = dict(joints or {"yaw": 1.15, "shoulder": 0.2, "wrist": 0.35})
    outs, hist, pending, k = [], [], [], 0
    dt, t, travel = 0.05, start_t, 0.0
    next_det = start_t
    while t < start_t + seconds:
        if t >= next_det:                          # a frame is taken now, its detection arrives after `latency`
            u, v = cam.project(joints)
            pending.append((t + latency, u, v, k))
            next_det += 1.0 / det_hz
            k += 1
        dets = None
        if pending and pending[0][0] <= t:
            _, u, v, kk = pending.pop(0)
            dets = [] if drop(kk) else [Det(u, v, 60, 70, conf(t), "capsicum", cam.point)]
        out = scanner.tick(t, dt, joints, base_speed, travel, dets, lambda p: cam.project(joints), CAM, SIZE)
        for j in joints:
            joints[j] += out.velocities[j] * dt
        travel += travel_rate * dt if not out.pause_base else 0.0
        if out.pixel_error:
            hist.append(math.hypot(*out.pixel_error))
        outs.append(out)
        t += dt
    return outs, joints, hist


def test_sweep_frequency_scales_with_speed_within_servo_limits():
    s = CanopyScanner(Params(footprint_width=0.6, overlap=0.3, f_min=0.05, f_max=0.2, max_vel=0.35))
    assert s.sweep_frequency(0.0) == 0.05
    assert math.isclose(s.sweep_frequency(0.05), 0.05 / 0.42)
    assert s.sweep_frequency(5.0) <= 0.2
    assert 2 * math.pi * s.p.sweep_amplitude * s.sweep_frequency(5.0) <= s.p.max_vel   # sweep within servo speed


def test_slow_detector_slows_the_sweep_and_the_base():
    s = CanopyScanner(Params(footprint_width=0.6, overlap=0.3, frames_per_sweep=8.0))
    fast = s.coverage_speed()
    s.det_rate = 1.0                                  # 1 Hz detector: <= 1/8 Hz sweep
    assert math.isclose(s.f_cap(), 0.125) and s.sweep_frequency(1.0) == 0.125
    assert math.isclose(s.coverage_speed(), 0.125 * 0.42) and s.coverage_speed() < fast


def test_pid_centres_slowly_without_overshoot_and_verifies():
    s, cam = CanopyScanner(), FakeCamera(az=1.30, el=0.50)
    outs, joints, hist = run(s, cam, 15.0, det_hz=1.0, latency=0.6)
    first = next(i for i, o in enumerate(outs) if o.state != SWEEP)      # the first detection arrives after 0.6 s
    assert outs[first].state == IBVS and outs[first].pause_base
    events = [o.event for o in outs if o.event]
    assert any(e.startswith("verified") for e in events)
    assert outs[-1].state == SWEEP and len(s.visited) == 1
    # speed / acceleration within the servo limits
    assert max(abs(v) for o in outs for v in o.velocities.values()) <= s.p.max_vel + 1e-9
    # converged monotonically-ish: the error never grows past its start, and the overshoot (sign flip) is tiny
    assert max(hist) <= hist[0] + 1.0
    for k in (0, 1):                               # overshoot: swing past centre to the other side
        err = [o.pixel_error[k] for o in outs if o.pixel_error]
        sign = math.copysign(1.0, err[0])
        assert max(-sign * e for e in err) < 5.0, f"axis {k} overshoots by {max(-sign * e for e in err):.1f} px"


def test_handled_vegetable_is_not_triggered_again():
    s, cam = CanopyScanner(), FakeCamera()
    run(s, cam, 15.0)
    assert len(s.visited) == 1
    outs, _, _ = run(s, cam, 3.0, start_t=20.0)
    assert all(o.state == SWEEP for o in outs)


def test_occluded_vegetable_peeks_above_then_below_then_advances_then_is_flagged():
    s, cam = CanopyScanner(Params(center_timeout_s=4.0, peek_hold_s=2.0, max_advances=2, advance_dist=0.08)), \
        FakeCamera()
    outs, joints, _ = run(s, cam, 60.0, conf=lambda t: 0.5, travel_rate=0.1)   # never confident
    events = [o.event for o in outs if o.event]
    order = [e.split(":")[0] for e in events]
    assert "not confident" in order and "peek from below" in order
    assert sum(e.startswith("advance") for e in events) == 2
    assert sum(e.startswith("peek from below") for e in events) == 1    # peeks once; re-checks after advances only
    assert events[-1].startswith("unresolved") and outs[-1].state == SWEEP
    res = [o.resolved for o in outs if o.resolved]
    assert res[-1][1] == "unresolved"
    shoulders = [o for o in outs if o.state == PEEK]
    assert shoulders and any(o.state == ADVANCE and not o.pause_base for o in outs)


def test_vegetable_seen_only_after_a_peek_is_verified():
    s, cam = CanopyScanner(Params(center_timeout_s=4.0, peek_hold_s=3.0)), FakeCamera()
    outs, _, _ = run(s, cam, 30.0, conf=lambda t: 0.9 if t > 9.0 else 0.4)        # leaf in the way until 9 s
    events = [o.event for o in outs if o.event]
    assert any(e.startswith("verified while peeking") for e in events)


def test_lost_target_is_peeked_not_dropped():
    s, cam = CanopyScanner(Params(lost_timeout_s=3.0)), FakeCamera()
    outs, _, _ = run(s, cam, 12.0, drop=lambda k: k >= 1)          # seen once, then hidden
    assert any(o.event.startswith("lost: peek from above") for o in outs)


def test_unreachable_detection_is_not_triggered():
    s = CanopyScanner()
    out = s.tick(0.0, 0.05, {"yaw": 1.45, "shoulder": 0.2, "wrist": 0.35}, 0.0, 0.0,
                 [Det(20, 240, 60, 60, 0.9, "c", (2.0, 0.5, 0.3))], lambda p: (20, 240), CAM, SIZE)
    assert out.state == SWEEP


def test_unresolved_vegetable_is_flagged_on_its_record_or_as_placeholder(tmp_path):
    reg = CropRegistry(str(tmp_path / "f.db"), radius=0.12, confirm_count=3)
    rec, _, _ = reg.observe("capsicum", "ripe", 0.7, 1.0, 0.5, 0.3)
    assert reg.flag_for_review(1.05, 0.5, 0.3, 1.0).id == rec.id and reg.get(rec.id).needs_review == 1
    ph = reg.flag_for_review(3.0, 0.5, 0.3, 2.0)              # nothing there yet: placeholder, unconfirmed
    assert ph.id != rec.id and ph.needs_review == 1 and ph.confirmed == 0 and ph.veg_type == "unknown"
    reg.set_reviewed(rec.id, False)
    assert reg.get(rec.id).needs_review == 0
