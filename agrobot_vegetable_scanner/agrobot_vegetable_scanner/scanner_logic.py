"""Canopy scanner state machine (ROS-free): deterministic sweep, then stop and verify every vegetable.

Joints: yaw (arm_base_yaw_joint, + = camera turns left), shoulder and wrist pitch (+ = toward the camera's view /
camera tilts down). Every tick returns joint VELOCITIES (rad/s) for moveit_servo's JointJog input, plus whether the
base must be paused.

Built for slow, unreliable detection (the model runs on a Raspberry Pi at ~1 Hz and misses frames) and slow hobby
servos (MG90 / MG995): the visual loop does NOT react to each detection directly. Every detection is turned into a
map-frame point (camera ray x crop-row plane, done by the node), and the target is that point. The node projects it
into the image every tick with the arm's current pose, and a PID runs at the tick rate on the projected pixel error:
smooth, no stale-error overshoot, and it keeps the camera on the target between detections. Each matching detection
refines the point (running average). Commands are velocity- and acceleration-limited.

  SWEEP           yaw faces the row (scan_side), wrist pitch follows A*sin(phase) around the canopy centre; the
                  phase rate grows with base speed so consecutive footprints overlap.
  IBVS_CENTER     a detection of a vegetable not yet handled (its map point is not near a visited one) stops the base
                  and the PID centres it. Verified when `confirm_frames` fresh detections in a row are centred
                  (within center_tol_px) with conf >= high_conf_thresh and the box off the image border.
  OCCLUSION_PEEK  not verified (low confidence, or the target vanished / center_timeout): keep the PID on the target
                  while the shoulder moves to `peek_shoulders` in turn (0 = arm upright = camera highest: view from
                  above; + = leaning toward the row = lowest, closest: view from below). Each pose is held peek_hold_s
                  after it settles.
  ADVANCE         still not verified: the base drives on `advance_dist` (pause released) with the camera locked on the
                  target, then stops and IBVS_CENTER re-checks for recheck_timeout_s (no more peeks); up to
                  max_advances times.
  give up         marked visited and reported as UNRESOLVED (event "unresolved"), so the registry flags it for review.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

SWEEP, IBVS, PEEK, ADVANCE = "SWEEP", "IBVS_CENTER", "OCCLUSION_PEEK", "ADVANCE"
JOINTS = ("yaw", "shoulder", "wrist")


@dataclass
class Det:
    u: float          # bounding-box centre (px)
    v: float
    w: float          # box size (px)
    h: float
    conf: float
    label: str = ""
    p: tuple | None = None     # map-frame point (ray x row plane), None if the ray hits no plane


@dataclass
class Params:
    side_yaw: float = 1.15            # rad, |yaw| while sweeping (+ left row, - right row)
    scan_shoulder: float = 0.2        # rad, shoulder posture while sweeping / centring
    sweep_center: float = 0.35        # rad wrist pitch at the canopy centre
    sweep_amplitude: float = 0.30     # rad
    f_min: float = 0.05               # Hz, sweep frequency limits
    f_max: float = 0.20
    footprint_width: float = 0.6      # m along the row seen in one image (2 * row distance * tan(hfov / 2))
    overlap: float = 0.3
    frames_per_sweep: float = 8.0     # detector frames per sweep period: limits the sweep (and so the base) to the
    #                                   detector's real rate, so nothing slips between two slow detections
    k_track: float = 1.5              # 1/s, posture tracking gain (sweep, shoulder, return)
    max_vel: float = 0.35             # rad/s per joint: hobby servos (MG90 / MG995)
    max_acc: float = 0.8              # rad/s^2 per joint
    # PID on the projected angle error (rad): yaw on the horizontal, wrist on the vertical axis
    kp: float = 1.0
    ki: float = 0.1
    kd: float = 0.08
    i_limit: float = 0.15             # rad*s, integral clamp (anti-windup)
    d_alpha: float = 0.3              # derivative low-pass (0..1, 1 = unfiltered)
    min_trigger_conf: float = 0.15
    high_conf_thresh: float = 0.80
    border_margin_px: float = 12.0
    center_tol_px: float = 30.0
    confirm_frames: int = 2           # fresh centred, confident detections in a row that verify a vegetable
    settle_vel: float = 0.05          # rad/s: arm counts as still below this (a detection while moving is not used
    #                                   for the centred check: the frame may be older than the pose)
    match_radius: float = 0.12        # m, a detection belongs to the target if its map point is this close
    visited_radius: float = 0.15      # m, vegetables near a handled one are not triggered again
    center_timeout_s: float = 10.0    # centring without verification -> peek
    lost_timeout_s: float = 4.0       # no matching detection for this long while centring -> peek
    peek_shoulders: tuple = (0.0, 0.8)   # above (upright, highest camera), below (leaning in, lowest / closest)
    peek_hold_s: float = 4.0          # look from each peek pose this long once it has settled
    advance_dist: float = 0.08        # m the base drives on before a re-check
    max_advances: int = 2
    advance_timeout_s: float = 15.0   # base did not move (no Nav2 goal?): give up the advance
    recheck_timeout_s: float = 5.0    # after an advance: centre and look this long (no peeks), then advance / give up
    yaw_limit: float = 1.49           # rad reachable (joint limit 1.5708 minus Servo's joint_limit_margins)
    wrist_limit: float = 1.49
    shoulder_limit: float = 1.49


@dataclass
class Target:
    p: tuple                  # map point estimate (running average)
    n: int = 1
    conf: float = 0.0
    det: Det | None = None    # latest matching detection
    t_seen: float = 0.0
    advances: int = 0


@dataclass
class Output:
    velocities: dict
    state: str
    pause_base: bool = False
    target: Target | None = None
    predicted: tuple | None = None        # projected target pixel (u, v)
    pixel_error: tuple | None = None
    sweep_hz: float = 0.0
    event: str = ""
    resolved: tuple | None = None         # (map point, "verified" | "unresolved", target) when a vegetable is done


class Pid:
    def __init__(self, p: Params):
        self.p = p
        self.reset()

    def reset(self) -> None:
        self.i = 0.0
        self.prev = None
        self.d = 0.0

    def step(self, e: float, dt: float) -> float:
        p = self.p
        if dt <= 0:
            return p.kp * e
        if abs(e) < 0.3:              # conditional integration: no wind-up during large slews
            self.i = max(-p.i_limit, min(p.i_limit, self.i + e * dt))
        if self.prev is not None:
            self.d = p.d_alpha * (e - self.prev) / dt + (1 - p.d_alpha) * self.d
        self.prev = e
        return p.kp * e + p.ki * self.i + p.kd * self.d


@dataclass
class CanopyScanner:
    p: Params = field(default_factory=Params)
    state: str = SWEEP
    phase: float = 0.0
    target: Target | None = None
    visited: list = field(default_factory=list)       # map points of vegetables already handled
    t_state: float = 0.0
    centred_frames: int = 0
    peek_idx: int = 0
    t_peek_settled: float | None = None
    travel_start: float = 0.0
    near_miss: float | None = None     # m, closest unmatched detection to the target while centring (diagnostics)
    last_vel: dict = field(default_factory=lambda: {j: 0.0 for j in JOINTS})

    def __post_init__(self):
        self.pid_yaw, self.pid_wrist = Pid(self.p), Pid(self.p)

    # ---------------------------------------------------------------- helpers
    det_rate: float = 0.0                       # Hz, measured detection rate (0 = unknown)

    def f_cap(self) -> float:
        """Fastest allowed sweep: servo speed, f_max, and >= frames_per_sweep detector frames per period."""
        f = min(self.p.f_max, 0.9 * self.p.max_vel / (2 * math.pi * max(1e-3, self.p.sweep_amplitude)))
        if self.det_rate > 0:
            f = min(f, self.det_rate / max(1.0, self.p.frames_per_sweep))
        return max(self.p.f_min, f)

    def sweep_frequency(self, base_speed: float) -> float:
        need = abs(base_speed) / max(1e-3, self.p.footprint_width * (1.0 - self.p.overlap))
        return min(max(self.p.f_min, need), self.f_cap())

    def coverage_speed(self) -> float:
        """Fastest base speed (m/s) whose footprints still overlap at the fastest allowed sweep."""
        return self.f_cap() * self.p.footprint_width * (1.0 - self.p.overlap)

    def _limit(self, vel: dict, dt: float) -> dict:
        """Velocity and acceleration limits (slow hobby servos), remembered for the next tick."""
        out = {}
        for j in JOINTS:
            v = max(-self.p.max_vel, min(self.p.max_vel, vel.get(j, 0.0)))
            dv = self.p.max_acc * max(dt, 1e-3)
            v = max(self.last_vel[j] - dv, min(self.last_vel[j] + dv, v))
            out[j] = v
        self.last_vel = out
        return out

    def _posture(self, desired: dict, joints: dict, ff: dict | None = None) -> dict:
        ff = ff or {}
        return {j: ff.get(j, 0.0) + self.p.k_track * (desired[j] - joints[j]) for j in desired}

    @staticmethod
    def _near_border(d: Det, width: int, height: int, m: float) -> bool:
        return (d.u - d.w / 2 <= m or d.v - d.h / 2 <= m or d.u + d.w / 2 >= width - m or
                d.v + d.h / 2 >= height - m)

    def _reachable(self, u: float, v: float, joints: dict, cam) -> bool:
        fx, fy, cx, cy = cam
        return (abs(joints["yaw"] - math.atan2(u - cx, fx)) <= self.p.yaw_limit and
                abs(joints["wrist"] + math.atan2(v - cy, fy)) <= self.p.wrist_limit)

    def _visited(self, pt) -> bool:
        return any(math.dist(pt, q) <= self.p.visited_radius for q in self.visited)

    def _still(self) -> bool:
        return all(abs(v) < self.p.settle_vel for v in self.last_vel.values())

    def _enter(self, state: str, t: float) -> None:
        self.state, self.t_state = state, t
        self.centred_frames = 0
        if state == PEEK:
            self.peek_idx, self.t_peek_settled = 0, None
        if state == IBVS:
            self.near_miss = None

    def _done(self, t: float, outcome: str) -> tuple:
        res = (self.target.p, outcome, self.target)
        self.visited.append(self.target.p)
        self.target = None
        self.pid_yaw.reset()
        self.pid_wrist.reset()
        self._enter(SWEEP, t)
        return res

    # ---------------------------------------------------------------- main
    def tick(self, t: float, dt: float, joints: dict, base_speed: float, base_travel: float, dets: list[Det] | None,
             project: Callable[[tuple], tuple | None], cam: tuple, image_size: tuple) -> Output:
        """dets: the detections of a NEW detection message this tick (None if no new message).
        project(point) -> (u, v) of a map point in the current image, or None (behind the camera)."""
        fx, fy, cx, cy = cam
        width, height = image_size
        f = self.sweep_frequency(base_speed)
        self.phase = (self.phase + 2 * math.pi * f * dt) % (2 * math.pi)

        if self.state == SWEEP:
            cands = [d for d in (dets or []) if d.p is not None and d.conf >= self.p.min_trigger_conf and
                     not self._visited(d.p) and self._reachable(d.u, d.v, joints, cam)]
            if cands:
                d = min(cands, key=lambda d: math.hypot(d.u - cx, d.v - cy))
                self.target = Target(p=tuple(d.p), conf=d.conf, det=d, t_seen=t)
                self.pid_yaw.reset()
                self.pid_wrist.reset()
                self._enter(IBVS, t)
                return self._centre(t, dt, joints, project, cam, image_size, f,
                                    event=f"new vegetable conf={d.conf:.2f}: stop and centre")
            a = self.p.sweep_amplitude
            desired = {"yaw": self.p.side_yaw, "shoulder": self.p.scan_shoulder,
                       "wrist": self.p.sweep_center + a * math.sin(self.phase)}
            ff = {"wrist": a * math.cos(self.phase) * 2 * math.pi * f}
            return Output(self._limit(self._posture(desired, joints, ff), dt), SWEEP, sweep_hz=f)

        # ---- a target is being handled: fold in matching detections
        tgt = self.target
        fresh_match = None
        for d in dets or []:
            if d.p is not None and math.dist(d.p, tgt.p) <= self.p.match_radius:
                if fresh_match is None or math.dist(d.p, tgt.p) < math.dist(fresh_match.p, tgt.p):
                    fresh_match = d
        for d in dets or []:
            if d is not fresh_match and d.p is not None:
                dist = math.dist(d.p, tgt.p)
                self.near_miss = dist if self.near_miss is None else min(self.near_miss, dist)
        if fresh_match is not None:
            n = tgt.n + 1
            tgt.p = tuple((a * tgt.n + b) / n for a, b in zip(tgt.p, fresh_match.p))
            tgt.n, tgt.conf, tgt.det, tgt.t_seen = n, fresh_match.conf, fresh_match, t

        def verified_now() -> bool:
            d = fresh_match
            return (d is not None and self._still() and d.conf >= self.p.high_conf_thresh and
                    math.hypot(d.u - cx, d.v - cy) <= self.p.center_tol_px and
                    not self._near_border(d, width, height, self.p.border_margin_px))

        event, resolved = "", None
        if self.state == IBVS:
            if fresh_match is not None:
                self.centred_frames = self.centred_frames + 1 if verified_now() else 0
            if self.centred_frames >= self.p.confirm_frames:
                resolved = self._done(t, "verified")
                event = f"verified (conf {tgt.conf:.2f}, {tgt.n} sightings)"
            elif tgt.advances > 0 and t - self.t_state > self.p.recheck_timeout_s:
                # re-check after an advance: the peeks were already tried, go straight to the next step
                if tgt.advances >= self.p.max_advances:
                    resolved = self._done(t, "unresolved")
                    event = "unresolved after peeks and advances: flagged for review"
                else:
                    tgt.advances += 1
                    self.travel_start = base_travel
                    self._enter(ADVANCE, t)
                    event = f"advance {tgt.advances}/{self.p.max_advances}: drive on {self.p.advance_dist} m"
            elif tgt.advances == 0 and (t - tgt.t_seen > self.p.lost_timeout_s or
                                        t - self.t_state > self.p.center_timeout_s):
                why = "lost" if t - tgt.t_seen > self.p.lost_timeout_s else "not confident"
                if why == "lost" and self.near_miss is not None:
                    why += f" (closest other detection {self.near_miss * 100:.0f} cm away)"
                self._enter(PEEK, t)
                event = f"{why}: peek from above"
        elif self.state == PEEK:
            if fresh_match is not None and verified_now():
                self.centred_frames += 1
            if self.centred_frames >= 1:          # one confident centred view from a peek pose is enough
                resolved = self._done(t, "verified")
                event = f"verified while peeking (conf {tgt.conf:.2f})"
            else:
                sp = self.p.peek_shoulders[self.peek_idx]
                if self.t_peek_settled is None and abs(joints["shoulder"] - sp) < 0.05 and self._still():
                    self.t_peek_settled = t
                if self.t_peek_settled is not None and t - self.t_peek_settled >= self.p.peek_hold_s:
                    self.peek_idx += 1
                    self.t_peek_settled = None
                    if self.peek_idx >= len(self.p.peek_shoulders):
                        if tgt.advances >= self.p.max_advances:
                            resolved = self._done(t, "unresolved")
                            event = "unresolved after peeks and advances: flagged for review"
                        else:
                            tgt.advances += 1
                            self.travel_start = base_travel
                            self._enter(ADVANCE, t)
                            event = f"advance {tgt.advances}/{self.p.max_advances}: drive on {self.p.advance_dist} m"
                    else:
                        event = "peek from below"
        elif self.state == ADVANCE:
            moved = abs(base_travel - self.travel_start)
            if moved >= self.p.advance_dist or t - self.t_state > self.p.advance_timeout_s:
                self._enter(IBVS, t)
                tgt.t_seen = t
                event = "re-check after advance" if moved >= self.p.advance_dist else "base did not move: re-check"

        if resolved is not None:
            out = self._sweep_return(joints, dt, f)
            out.event, out.resolved = event, resolved
            return out
        return self._centre(t, dt, joints, project, cam, image_size, f, event=event)

    def _centre(self, t, dt, joints, project, cam, image_size, f, event="") -> Output:
        """PID on the projected target pixel; shoulder to the current posture; base paused except in ADVANCE."""
        fx, fy, cx, cy = cam
        tgt = self.target
        pred = project(tgt.p)
        if pred is None or not self._reachable(pred[0], pred[1], joints, cam):
            res = self._done(t, "unresolved")
            out = self._sweep_return(joints, dt, f)
            out.event, out.resolved = (event + "; " if event else "") + "target out of the arm's reach", res
            return out
        eu, ev = pred[0] - cx, pred[1] - cy
        shoulder_sp = (self.p.peek_shoulders[min(self.peek_idx, len(self.p.peek_shoulders) - 1)]
                       if self.state == PEEK else self.p.scan_shoulder)
        vel = {"yaw": -self.pid_yaw.step(math.atan2(eu, fx), dt),
               "wrist": self.pid_wrist.step(math.atan2(ev, fy), dt),
               "shoulder": self.p.k_track * (shoulder_sp - joints["shoulder"])}
        return Output(self._limit(vel, dt), self.state, pause_base=self.state != ADVANCE, target=tgt,
                      predicted=pred, pixel_error=(eu, ev), sweep_hz=f, event=event)

    def _sweep_return(self, joints: dict, dt: float, f: float) -> Output:
        a = self.p.sweep_amplitude
        desired = {"yaw": self.p.side_yaw, "shoulder": self.p.scan_shoulder,
                   "wrist": self.p.sweep_center + a * math.sin(self.phase)}
        return Output(self._limit(self._posture(desired, joints), dt), SWEEP, sweep_hz=f)
