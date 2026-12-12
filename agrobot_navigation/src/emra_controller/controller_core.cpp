#include "agrobot_emra_controller/controller_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace agrobot_emra_controller
{

namespace
{
inline double wrap(double a)
{
  while (a > M_PI) {a -= 2 * M_PI;}
  while (a < -M_PI) {a += 2 * M_PI;}
  return a;
}
}  // namespace

void ControllerCore::setParams(const CoreParams & p)
{
  p_ = p;
  p_.num_knots = std::clamp(p_.num_knots, 2, kMaxKnots);
  p_.rollout_dt = std::max(0.02, p_.rollout_dt);
  p_.horizon_s = std::clamp(p_.horizon_s, p_.rollout_dt, p_.rollout_dt * kMaxSteps);   // never 0: it divides below
  // Rectangle (with padding, like the Nav2 footprint) covered by three equal circles at -c, 0, +c on the x axis.
  // c = 2/3 hx balances the two worst points (the corner and the gap between neighbouring circles), so the
  // circles overshoot the sides by only ~1 cm (the old r = W/2 + 3 cm was ~2 cm stricter than the Nav2 footprint).
  const double hx = 0.5 * p_.foot_length + p_.foot_padding, hy = 0.5 * p_.foot_width + p_.foot_padding;
  const double c = 2.0 * hx / 3.0;
  cr_ = std::sqrt(hy * hy + 0.25 * c * c);
  cx_ = {-c, 0.0, c};
  prev_valid_ = false;
}

void ControllerCore::setPlan(const std::vector<Vec2> & plan)
{
  plan_ = plan;
  samples_.clear();
  tangent_.clear();
  if (plan_.empty()) {return;}
  double len = 0.0;
  for (size_t i = 1; i < plan_.size(); ++i) {len += std::hypot(plan_[i].x - plan_[i - 1].x, plan_[i].y - plan_[i - 1].y);}
  const int n = std::max(1, static_cast<int>(std::ceil(len / 0.05)));
  ds_ = std::max(1e-3, len / n);
  samples_.reserve(n + 1);
  samples_.push_back(plan_[0]);
  double done = 0.0;                                   // arc length at the start of segment i
  size_t i = 0;
  for (int k = 1; k <= n && plan_.size() > 1; ++k) {
    const double s = k * len / n;
    double seg = std::hypot(plan_[i + 1].x - plan_[i].x, plan_[i + 1].y - plan_[i].y);
    while (done + seg < s && i + 2 < plan_.size()) {
      done += seg;
      ++i;
      seg = std::hypot(plan_[i + 1].x - plan_[i].x, plan_[i + 1].y - plan_[i].y);
    }
    const double u = seg > 1e-9 ? std::clamp((s - done) / seg, 0.0, 1.0) : 1.0;
    samples_.push_back({plan_[i].x + u * (plan_[i + 1].x - plan_[i].x), plan_[i].y + u * (plan_[i + 1].y - plan_[i].y)});
  }
  // heading over +-2 samples: removes the staircase of grid-planner paths
  const int m = static_cast<int>(samples_.size());
  tangent_.assign(m, 0.0);
  for (int k = 0; k < m; ++k) {
    const Vec2 & p0 = samples_[std::max(0, k - 2)], & p1 = samples_[std::min(m - 1, k + 2)];
    tangent_[k] = std::atan2(p1.y - p0.y, p1.x - p0.x);
  }
}

int ControllerCore::nearestSample(double x, double y) const
{
  int best = 0;
  double bd = 1e18;
  for (int k = 0; k < static_cast<int>(samples_.size()); ++k) {
    const double d = (samples_[k].x - x) * (samples_[k].x - x) + (samples_[k].y - y) * (samples_[k].y - y);
    if (d < bd) {bd = d; best = k;}
  }
  return best;
}

ControllerCore::Projection ControllerCore::project(double x, double y, int hint) const
{
  Projection pr;
  const int m = static_cast<int>(samples_.size());
  if (m == 0) {return pr;}
  auto d2 = [&](int k) {return (samples_[k].x - x) * (samples_[k].x - x) + (samples_[k].y - y) * (samples_[k].y - y);};
  int j = std::clamp(hint, 0, m - 1);
  double bd = d2(j);
  // walk to the local minimum (a window of 3 samples = 15 cm bridges small bumps); the plan cannot be skipped
  // across to a later part that only happens to pass nearby
  for (bool moved = true; moved; ) {
    moved = false;
    const int c = j;
    for (int k = std::max(0, c - 3); k <= std::min(m - 1, c + 3); ++k) {
      const double d = d2(k);
      if (d < bd - 1e-12) {bd = d; j = k; moved = true;}
    }
  }
  const double th = tangent_[j];
  const double rx = x - samples_[j].x, ry = y - samples_[j].y;
  double along = rx * std::cos(th) + ry * std::sin(th);
  along = std::clamp(along, j == 0 ? 0.0 : -ds_, j == m - 1 ? 0.0 : ds_);
  pr.idx = j;
  pr.s = j * ds_ + along;
  pr.dist = std::sqrt(std::max(0.0, bd - along * along));
  pr.tangent = th;
  return pr;
}

ControllerCore::Target ControllerCore::findTarget(const Pose2 & r) const
{
  Target t;
  if (samples_.empty()) {t.p = {r.x, r.y}; t.tangent = r.th; return t;}
  const int m = static_cast<int>(samples_.size());
  t.idx = nearestSample(r.x, r.y);
  const int k = std::min(m - 1, t.idx + static_cast<int>(std::lround(p_.lookahead / ds_)));
  t.p = samples_[k];
  t.tangent = m > 1 ? tangent_[k] : r.th;
  t.s = k * ds_;
  t.goal_dist = remaining_ >= 0.0 ? remaining_ : std::hypot(samples_.back().x - r.x, samples_.back().y - r.y);
  return t;
}

double ControllerCore::curvatureCap(int idx, double wmax) const
{
  const int m = static_cast<int>(tangent_.size());
  const int span = std::max(2, static_cast<int>(std::lround(0.3 / ds_)));            // curvature over 30 cm
  const int last = std::min(m - 1, idx + static_cast<int>(std::lround(p_.curvature_window_m / ds_)));
  double kmax = 0.0;
  for (int k = idx; k + span <= last; ++k) {
    kmax = std::max(kmax, std::abs(wrap(tangent_[k + span] - tangent_[k])) / (span * ds_));
  }
  if (kmax < 1e-6) {return 1e9;}
  return std::max(p_.curvature_min_v, p_.curvature_w_frac * wmax / kmax);
}

void ControllerCore::followSeed(
  const Pose2 & robot, double v0, double w0, int idx, double vcap, double wmax, double * knots) const
{
  const int K = p_.num_knots;
  const double dtk = p_.horizon_s / K;
  constexpr int kSub = 4;
  const double dt = dtk / kSub;
  Pose2 p = robot;
  double v = v0, w = w0;
  const int look = std::max(1, static_cast<int>(std::lround(0.35 / ds_)));
  int j = idx;
  for (int k = 0; k < K; ++k) {
    for (int i = 0; i < kSub; ++i) {
      j = project(p.x, p.y, j).idx;
      const Vec2 & q = samples_[std::min(static_cast<int>(samples_.size()) - 1, j + look)];
      const double alpha = wrap(std::atan2(q.y - p.y, q.x - p.x) - p.th);
      const double ld = std::max(0.15, std::hypot(q.x - p.x, q.y - p.y));
      double tv = 0.0, tw = (alpha > 0 ? 1 : -1) * wmax;
      if (std::abs(alpha) <= 1.2) {
        tv = vcap * std::max(0.35, std::cos(alpha));
        tw = 2.0 * std::sin(alpha) / ld * tv;
        if (std::abs(tw) > wmax) {tv *= wmax / std::abs(tw); tw = std::copysign(wmax, tw);}
      }
      v += std::clamp(tv - v, -p_.dec_v * dt, p_.acc_v * dt);
      w += std::clamp(tw - w, -p_.acc_w * dt, p_.acc_w * dt);
      const double th_mid = p.th + 0.5 * w * dt;
      p.x += v * std::cos(th_mid) * dt;
      p.y += v * std::sin(th_mid) * dt;
      p.th = wrap(p.th + w * dt);
    }
    knots[k] = v;
    knots[K + k] = w;
  }
}

// profile value at time t, linear through (0, v0) and the knots at (k+1) * H / K
static inline double lerpKnots(const double * kn, int K, double H, double v0, double t)
{
  const double dtk = H / K;
  const double s = t / dtk;
  if (s <= 1.0) {return v0 + (kn[0] - v0) * s;}
  const int k = std::min(static_cast<int>(s), K) - 1;       // segment between knot k and k + 1
  if (k + 1 >= K) {return kn[K - 1];}
  const double f = s - (k + 1);
  return kn[k] + (kn[k + 1] - kn[k]) * f;
}

void ControllerCore::profile(const double * knots, double v0, double w0, double * vs, double * ws) const
{
  const int K = p_.num_knots;
  const int N = static_cast<int>(std::lround(p_.horizon_s / p_.rollout_dt));
  for (int i = 0; i < N; ++i) {
    const double t = (i + 0.5) * p_.rollout_dt;               // midpoint of the step
    vs[i] = lerpKnots(knots, K, p_.horizon_s, v0, t);
    ws[i] = lerpKnots(knots + K, K, p_.horizon_s, w0, t);
  }
}

double ControllerCore::dynPen(const MovingObstacle & o, double t, const Pose2 & p, double rr) const
{
  const double ox = o.x + o.vx * t, oy = o.y + o.vy * t, ct = std::cos(p.th), st = std::sin(p.th);
  double worst = -1e9;                       // > 0: penetration (m), < 0: clearance
  for (int c = 0; c < 3; ++c) {
    worst = std::max(worst, o.r + rr - std::hypot(p.x + cx_[c] * ct - ox, p.y + cx_[c] * st - oy));
  }
  return worst;
}

Evaluation ControllerCore::evaluate(
  const double * x, const Pose2 & robot, double v0, double w0, const Target & tg, const double * base,
  CoreOutput * out) const
{
  const int K = p_.num_knots;
  const int N = static_cast<int>(std::lround(p_.horizon_s / p_.rollout_dt));
  double kn[2 * kMaxKnots];
  for (int j = 0; j < 2 * K; ++j) {kn[j] = base[j] + x[j];}
  double vs[kMaxSteps], ws[kMaxSteps];
  profile(kn, v0, w0, vs, ws);

  Pose2 p = robot;
  Projection pr = project(robot.x, robot.y, tg.idx);
  const double huber = std::max(1e-3, p_.path_huber_m);
  double viol = 0.0, path_c = 0.0, head_c = 0.0, obst_c = 0.0, dyn_v = 0.0, dyn_c = 0.0;
  const double dt = p_.rollout_dt;
  const double rr = cr_ + p_.margin;
  // Penetration that already exists at the start pose is tolerated (pen_allow_) but must not grow; in escape mode
  // the trajectory must in addition END outside the envelope (its final penetration is added to the violation).
  double pen_end = 0.0, pen_sum = 0.0;
  if (out) {out->traj[0] = p; out->n_traj = N + 1;}
  for (int i = 0; i < N; ++i) {
    const double th_mid = p.th + 0.5 * ws[i] * dt;
    p.x += vs[i] * std::cos(th_mid) * dt;
    p.y += vs[i] * std::sin(th_mid) * dt;
    p.th = wrap(p.th + ws[i] * dt);
    const double ct = std::cos(p.th), st = std::sin(p.th);
    for (int c = 0; c < 3; ++c) {
      const double d = grid_.obstacleDist(p.x + cx_[c] * ct, p.y + cx_[c] * st);
      const double pen = d < 0 ? rr : std::max(0.0, rr - d);
      viol += std::max(0.0, pen - pen_allow_);
      pen_sum += pen;
      if (i == N - 1) {pen_end += pen;}
    }
    if (!samples_.empty()) {
      pr = project(p.x, p.y, pr.idx);
      const double d = std::min(pr.dist, 1.5);
      path_c += d < huber ? 0.5 * d * d / huber : d - 0.5 * huber;
      head_c += 1.0 - std::cos(p.th - pr.tangent);
    }
    obst_c += grid_.cost01(p.x, p.y);
    for (size_t m = 0; m < moving_.size(); ++m) {
      const double pen = dynPen(moving_[m], (i + 1) * dt, p, rr);
      dyn_v += std::max(0.0, pen - dyn_allow_[m]);
      const double near = std::clamp((pen + p_.dyn_margin) / std::max(1e-3, p_.dyn_margin), 0.0, 1.0);
      dyn_c += near * near;
    }
    if (out) {out->traj[i + 1] = p;}
  }
  // after the horizon the robot is assumed to stand at the end pose: a moving obstacle must not run into it either
  const int tail = moving_.empty() ? 0 : static_cast<int>(std::lround(p_.dyn_tail_s / dt));
  for (int j = 1; j <= tail; ++j) {
    for (size_t m = 0; m < moving_.size(); ++m) {
      dyn_v += std::max(0.0, dynPen(moving_[m], (N + j) * dt, p, rr) - dyn_allow_[m]);
    }
  }
  if (out) {out->stats.dyn_violation = dyn_v;}
  // what is left of the plan up to the target point, measured along the plan
  const double ev = samples_.empty() ? 0.0 : std::max(0.0, tg.s - pr.s);
  const double eh = samples_.empty() ? 0.0 : wrap(p.th - pr.tangent);
  double smooth = 0.0;
  for (int k = 0; k < K; ++k) {
    const double pv = k == 0 ? v0 : kn[k - 1], pw = k == 0 ? w0 : kn[K + k - 1];
    const double dv = (kn[k] - pv) / std::max(0.05, p_.max_v), dw = (kn[K + k] - pw) / std::max(0.05, p_.max_w);
    smooth += dv * dv + dw * dw;
  }
  const double dcv = (kn[0] - prev_cmd_v_) / std::max(0.05, p_.max_v);
  const double dcw = (kn[K] - prev_cmd_w_) / std::max(0.05, p_.max_w);
  double rev = 0.0;
  if (escape_) {for (int k = 0; k < K; ++k) {rev += std::max(0.0, -kn[k]) / std::max(0.05, p_.escape_speed);}}
  Evaluation e;
  e.violation = viol + (escape_ ? pen_end : 0.0) + dyn_v;
  e.cost = (escape_ ? p_.escape_pen_weight * pen_sum * dt : 0.0) + p_.escape_reverse_penalty * rev / K + p_.w_path * (path_c / N) + p_.w_path_heading * (head_c / N) + p_.w_progress * ev + p_.w_heading * eh * eh +
    p_.w_obstacle * (obst_c / N) + p_.w_dynamic * (dyn_c / N) + p_.w_smooth * smooth / K + p_.w_change * (dcv * dcv + dcw * dcw);
  return e;
}

CoreOutput ControllerCore::compute(const Pose2 & robot, double v0, double w0, double now_s)
{
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  CoreOutput out;
  const int K = p_.num_knots, dim = 2 * K;
  const Target tg = findTarget(robot);

  // ---- penetration of the footprint circles at the start pose -> normal or escape mode ----
  const double rr = cr_ + p_.margin;
  double start_pen = 0.0;
  for (int c = 0; c < 3; ++c) {
    const double d = grid_.obstacleDist(robot.x + cx_[c] * std::cos(robot.th), robot.y + cx_[c] * std::sin(robot.th));
    pen0_[c] = d < 0 ? rr : std::max(0.0, rr - d);
    start_pen = std::max(start_pen, pen0_[c]);
  }
  dyn_allow_.assign(moving_.size(), 0.0);
  for (size_t m = 0; m < moving_.size(); ++m) {dyn_allow_[m] = std::max(0.0, dynPen(moving_[m], 0.0, robot, cr_ + p_.margin));}
  escape_ = start_pen > p_.escape_pen_tol;
  // normal mode: no circle may penetrate more than it already does; escape mode: a turning exit may swing a
  // circle slightly deeper for a moment (escape_slack), but the trajectory must END outside the envelope
  pen_allow_ = start_pen + (escape_ ? p_.escape_slack : 0.0);

  // ---- bounds from the limits (escape mode: slow, gentle turns, a little reverse allowed as a last resort) ----
  const double min_v = escape_ ? -p_.escape_speed : p_.min_v;
  const double wmax = escape_ ? std::min(p_.max_w, p_.escape_max_w) : p_.max_w;
  double vcap = speed_limit_ > 0 ? std::min(p_.max_v, speed_limit_) : p_.max_v;
  if (escape_) {vcap = std::min(vcap, p_.escape_speed);}
  if (p_.curvature_slowdown && !escape_ && !samples_.empty()) {vcap = std::min(vcap, curvatureCap(tg.idx, wmax));}
  vcap = std::max(0.04, vcap * std::clamp(tg.goal_dist / std::max(0.05, p_.goal_slowdown), 0.0, 1.0));
  vcap = std::min(vcap, p_.max_v);
  double lo[kMaxDim], hi[kMaxDim], vlo[kMaxKnots], vhi[kMaxKnots], wlo[kMaxKnots], whi[kMaxKnots];
  for (int k = 0; k < K; ++k) {
    const double tk = (k + 1) * p_.horizon_s / K;
    vlo[k] = std::max(min_v, v0 - p_.dec_v * tk);
    vhi[k] = std::max(vlo[k], std::min(vcap, v0 + p_.acc_v * tk));
    wlo[k] = std::max(-wmax, w0 - p_.acc_w * tk);
    whi[k] = std::max(wlo[k], std::min(wmax, w0 + p_.acc_w * tk));
  }

  // ---- seed profiles (absolute knot values) ----
  const double alpha = wrap(std::atan2(tg.p.y - robot.y, tg.p.x - robot.x) - robot.th);
  const double ld = std::max(0.3, std::hypot(tg.p.x - robot.x, tg.p.y - robot.y));
  std::array<double, 2 * kMaxKnots> pp{}, hold{}, stop{}, rot{}, follow{}, base{};
  {
    double v, w;
    if (std::abs(alpha) > 1.2) {v = 0.0; w = (alpha > 0 ? 1 : -1) * wmax * std::min(1.0, std::abs(alpha));}
    else {
      v = vcap * std::max(0.35, std::cos(alpha));
      w = std::clamp(v * 2.0 * std::sin(alpha) / ld, -wmax, wmax);
    }
    for (int k = 0; k < K; ++k) {
      pp[k] = std::clamp(v, vlo[k], vhi[k]); pp[K + k] = std::clamp(w, wlo[k], whi[k]);
      hold[k] = std::clamp(v0, vlo[k], vhi[k]); hold[K + k] = std::clamp(w0, wlo[k], whi[k]);
      stop[k] = std::clamp(0.0, vlo[k], vhi[k]); stop[K + k] = std::clamp(0.0, wlo[k], whi[k]);
      const double wr = (alpha > 0 ? 1 : -1) * wmax * 0.6 * (k < 2 ? 1.0 : 0.0);
      rot[k] = std::clamp(0.0, vlo[k], vhi[k]); rot[K + k] = std::clamp(wr, wlo[k], whi[k]);
    }
  }
  if (samples_.size() > 1) {
    followSeed(robot, v0, w0, tg.idx, vcap, wmax, follow.data());
    for (int k = 0; k < K; ++k) {
      follow[k] = std::clamp(follow[k], vlo[k], vhi[k]);
      follow[K + k] = std::clamp(follow[K + k], wlo[k], whi[k]);
    }
  } else {
    follow = pp;
  }
  const double age = now_s - prev_time_;
  const bool warm = prev_valid_ && age >= 0.0 && age < p_.warm_start_max_age_s;
  if (warm) {
    const double dtk = p_.horizon_s / K;
    for (int k = 0; k < K; ++k) {
      const double s = ((k + 1) * dtk + age) / dtk;                  // position in the old knot index space
      auto at = [&](const std::array<double, kMaxKnots> & a) {
          if (s >= K) {return a[K - 1];}
          const int i = static_cast<int>(s) - 1;
          if (i < 0) {return a[0];}
          return a[i] + (a[std::min(i + 1, K - 1)] - a[i]) * (s - (i + 1));
        };
      base[k] = std::clamp(at(prev_v_), vlo[k], vhi[k]);
      base[K + k] = std::clamp(at(prev_w_), wlo[k], whi[k]);
    }
  } else {
    base = follow;
  }
  for (int k = 0; k < K; ++k) {
    lo[k] = vlo[k] - base[k]; hi[k] = vhi[k] - base[k];
    lo[K + k] = wlo[k] - base[K + k]; hi[K + k] = whi[k] - base[K + k];
  }
  Seeds seeds;
  Vec zero{};
  seeds.add(zero);                                                    // the base itself (warm start)
  for (const auto * abs : {&follow, &pp, &hold, &stop, &rot}) {
    Vec s{};
    for (int j = 0; j < dim; ++j) {s[j] = std::clamp((*abs)[j] - base[j], lo[j], hi[j]);}
    seeds.add(s);
  }
  if (escape_) {
    // Escape seeds for EMRA: (1) a pure-pursuit arc towards the goal whose heading is tilted away from the nearest
    // obstacle (a gentle exit that still heads for the goal), (2) a short reverse as the last resort.
    std::array<double, 2 * kMaxKnots> arc{}, back{};
    double gx = 0.0, gy = 0.0;
    double dir = std::atan2(tg.p.y - robot.y, tg.p.x - robot.x);
    if (grid_.obstacleGrad(robot.x, robot.y, gx, gy)) {
      const double tx = std::cos(dir) + 0.8 * gx, ty = std::sin(dir) + 0.8 * gy;
      dir = std::atan2(ty, tx);
    }
    const double a2 = wrap(dir - robot.th);
    const double v2 = std::abs(a2) > 1.2 ? 0.0 : vcap * std::max(0.3, std::cos(a2));
    const double w2 = std::clamp(std::abs(a2) > 1.2 ? (a2 > 0 ? 1 : -1) * wmax * 0.6 : v2 * 2.0 * std::sin(a2) / ld, -wmax, wmax);
    for (int k = 0; k < K; ++k) {
      arc[k] = std::clamp(v2, vlo[k], vhi[k]); arc[K + k] = std::clamp(w2, wlo[k], whi[k]);
      back[k] = std::clamp(-0.5 * p_.escape_speed, vlo[k], vhi[k]); back[K + k] = std::clamp(0.0, wlo[k], whi[k]);
    }
    for (const auto * abs : {&arc, &back}) {
      Vec s{};
      for (int j = 0; j < dim; ++j) {s[j] = std::clamp((*abs)[j] - base[j], lo[j], hi[j]);}
      seeds.add(s);
    }
  }

  const EmraResult & r = emra_.run(
    [&](const double * x) {return evaluate(x, robot, v0, w0, tg, base.data(), nullptr);},
    dim, lo, hi, p_.emra, seeds);

  // ---- result ----
  double kn[2 * kMaxKnots];
  for (int j = 0; j < dim; ++j) {kn[j] = base[j] + r.best[j];}
  for (int k = 0; k < K; ++k) {
    kn[k] = std::clamp(kn[k], vlo[k], vhi[k]);
    kn[K + k] = std::clamp(kn[K + k], wlo[k], whi[k]);
  }
  Vec bestx{};
  for (int j = 0; j < dim; ++j) {bestx[j] = kn[j] - base[j];}
  Evaluation fin = evaluate(bestx.data(), robot, v0, w0, tg, base.data(), &out);
  out.v = lerpKnots(kn, K, p_.horizon_s, v0, p_.apply_at_s);
  out.w = lerpKnots(kn + K, K, p_.horizon_s, w0, p_.apply_at_s);
  // feasibility and the reported violation concern the static obstacles (the plugin stops / fails on those)
  out.stats.violation = std::max(0.0, fin.violation - out.stats.dyn_violation);
  out.feasible = out.stats.violation <= 1e-6;
  out.stats.moving = static_cast<int>(moving_.size());
  out.stats.cost = fin.cost;
  out.stats.iterations = r.iterations;
  out.stats.evaluations = r.evaluations;
  out.stats.t_max = r.t_max;
  out.stats.seed_best = r.initial_best < seeds.n ? r.initial_best : -1;
  out.stats.warm_start = warm;
  out.stats.escape = escape_;
  out.stats.start_pen = start_pen;
  for (int k = 0; k < K; ++k) {prev_v_[k] = kn[k]; prev_w_[k] = kn[K + k];}
  prev_valid_ = true;
  prev_time_ = now_s;
  prev_cmd_v_ = out.v;
  prev_cmd_w_ = out.w;
  out.stats.compute_ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
  return out;
}

}  // namespace agrobot_emra_controller
