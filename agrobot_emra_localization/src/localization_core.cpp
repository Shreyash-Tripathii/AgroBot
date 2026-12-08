#include "agrobot_emra_localization/localization_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "agrobot_emra_controller/local_grid.hpp"

namespace agrobot_emra_localization
{

using agrobot_emra_controller::Emra;
using agrobot_emra_controller::EmraParams;
using agrobot_emra_controller::Evaluation;
using agrobot_emra_controller::Seeds;
using agrobot_emra_controller::Vec;

double wrapAngle(double a)
{
  while (a > M_PI) {a -= 2 * M_PI;}
  while (a < -M_PI) {a += 2 * M_PI;}
  return a;
}

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrapAngle(a.th + b.th)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {-c * a.x - s * a.y, s * a.x - c * a.y, wrapAngle(-a.th)};
}

Pose2 between(const Pose2 & a, const Pose2 & b) {return compose(inverse(a), b);}

ScanPoints makeScanPoints(
  const float * ranges, int n, double angle_min, double angle_inc, double range_min, double range_max,
<<<<<<< HEAD
  const Pose2 & lidar, int max_beams)
{
=======
  const Pose2 & lidar, int max_beams, const Pose2 & motion, bool time_reversed)
{
  const bool deskew = motion.x != 0.0 || motion.y != 0.0 || motion.th != 0.0;
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
  std::vector<int> valid;
  valid.reserve(n);
  for (int i = 0; i < n; ++i) {
    const float r = ranges[i];
    if (std::isfinite(r) && r >= range_min && r <= range_max) {valid.push_back(i);}
  }
  ScanPoints s;
  const int m = std::min<int>(max_beams, static_cast<int>(valid.size()));
  s.x.reserve(m);
  s.y.reserve(m);
  for (int k = 0; k < m; ++k) {
    const int i = valid[static_cast<size_t>(static_cast<double>(k) * valid.size() / m)];
<<<<<<< HEAD
    const double a = lidar.th + angle_min + i * angle_inc;
    s.x.push_back(static_cast<float>(lidar.x + ranges[i] * std::cos(a)));
    s.y.push_back(static_cast<float>(lidar.y + ranges[i] * std::sin(a)));
=======
    Pose2 l = lidar;
    if (deskew && n > 1) {                      // lidar pose when this beam was measured (linear in time)
      double frac = static_cast<double>(i) / (n - 1);
      if (time_reversed) {frac = 1.0 - frac;}
      l = compose(Pose2{frac * motion.x, frac * motion.y, frac * motion.th}, lidar);
    }
    const double a = l.th + angle_min + i * angle_inc;
    s.x.push_back(static_cast<float>(l.x + ranges[i] * std::cos(a)));
    s.y.push_back(static_cast<float>(l.y + ranges[i] * std::sin(a)));
>>>>>>> 7200076ac0c03d8e653ff471ba1a25b68ba8c457
  }
  return s;
}

ScanPoints subsample(const ScanPoints & in, int max_beams)
{
  if (static_cast<int>(in.size()) <= max_beams) {return in;}
  ScanPoints s;
  for (int k = 0; k < max_beams; ++k) {
    const size_t i = static_cast<size_t>(static_cast<double>(k) * in.size() / max_beams);
    s.x.push_back(in.x[i]);
    s.y.push_back(in.y[i]);
  }
  return s;
}

void LikelihoodField::build(
  int width, int height, double resolution, double origin_x, double origin_y, const int8_t * data,
  double sigma, double max_dist, int occ_thr, int free_thr)
{
  w = width; h = height; res = resolution; ox = origin_x; oy = origin_y;
  const size_t n = static_cast<size_t>(w) * h;
  std::vector<uint8_t> cost(n, 0);
  free_.assign(n, 0);
  for (size_t i = 0; i < n; ++i) {
    if (data[i] >= occ_thr) {cost[i] = 254;}
    if (data[i] >= 0 && data[i] <= free_thr) {free_[i] = 1;}
  }
  // Only the SURFACE of obstacles attracts beam end points: an occupied cell counts if a 4-neighbour is not
  // occupied. Otherwise the inside of a thick wall scores like its surface and rotations that push the scan into
  // the wall cost nothing (AMCL's likelihood field has the same weakness).
  std::vector<uint8_t> surf(n, 0);
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) {
      const size_t k = static_cast<size_t>(j) * w + i;
      if (!cost[k]) {continue;}
      const bool edge = i == 0 || j == 0 || i == w - 1 || j == h - 1 || !cost[k - 1] || !cost[k + 1] ||
        !cost[k - w] || !cost[k + w];
      surf[k] = edge ? 254 : 0;
    }
  }
  agrobot_emra_controller::LocalGrid g;
  g.setCosts(w, h, res, ox, oy, surf.data());
  dist_ = g.obst;
  field_.resize(n);
  const double k = -0.5 / (sigma * sigma);
  for (size_t i = 0; i < n; ++i) {
    const double d = dist_[i];
    field_[i] = d < max_dist ? static_cast<float>(std::exp(k * d * d)) : 0.0f;
  }
}

double LikelihoodField::score(const Pose2 & p, const ScanPoints & s) const
{
  const size_t n = s.size();
  if (!n) {return 0.0;}
  const double c = std::cos(p.th), sn = std::sin(p.th), inv = 1.0 / res;
  double sum = 0.0;
  for (size_t k = 0; k < n; ++k) {
    const double X = p.x + c * s.x[k] - sn * s.y[k], Y = p.y + sn * s.x[k] + c * s.y[k];
    const int i = static_cast<int>((X - ox) * inv), j = static_cast<int>((Y - oy) * inv);
    if (X >= ox && Y >= oy && i < w && j < h) {sum += field_[static_cast<size_t>(j) * w + i];}
  }
  return sum / n;
}

double LikelihoodField::inlierFraction(const Pose2 & p, const ScanPoints & s, double thr) const
{
  const size_t n = s.size();
  if (!n) {return 0.0;}
  const double c = std::cos(p.th), sn = std::sin(p.th);
  int in = 0;
  for (size_t k = 0; k < n; ++k) {
    const double X = p.x + c * s.x[k] - sn * s.y[k], Y = p.y + sn * s.x[k] + c * s.y[k];
    const int i = static_cast<int>((X - ox) / res), j = static_cast<int>((Y - oy) / res);
    if (X >= ox && Y >= oy && i < w && j < h && field_[static_cast<size_t>(j) * w + i] > thr) {++in;}
  }
  return static_cast<double>(in) / n;
}

bool LikelihoodField::freeAt(double x, double y, double min_clearance) const
{
  if (x < ox || y < oy) {return false;}
  const int i = static_cast<int>((x - ox) / res), j = static_cast<int>((y - oy) / res);
  if (i >= w || j >= h) {return false;}
  const size_t k = static_cast<size_t>(j) * w + i;
  return free_[k] && dist_[k] >= min_clearance;
}

namespace
{
bool distinct(const Pose2 & a, const Pose2 & b, double dxy, double dth)
{
  return std::hypot(a.x - b.x, a.y - b.y) > dxy || std::abs(wrapAngle(a.th - b.th)) > dth;
}

// keep the best candidates that are mutually distinct
std::vector<Candidate> distinctModes(std::vector<Candidate> c, double dxy, double dth, size_t max_n)
{
  std::sort(c.begin(), c.end(), [](const Candidate & a, const Candidate & b) {return a.score > b.score;});
  std::vector<Candidate> out;
  for (const Candidate & k : c) {
    bool ok = true;
    for (const Candidate & o : out) {if (!distinct(k.pose, o.pose, dxy, dth)) {ok = false; break;}}
    if (ok) {out.push_back(k);}
    if (out.size() >= max_n) {break;}
  }
  return out;
}
}  // namespace

LocalResult refine(const LikelihoodField & f, const ScanPoints & scan, const Pose2 & centre, const LocalParams & p,
  bool use_prior)
{
  Emra emra;
  EmraParams ep;
  ep.pop_size = p.pop;
  ep.max_iterations = p.iters;
  ep.min_iterations = std::min(p.iters, 8);
  ep.stall_iterations = std::max(6, p.iters / 3);
  ep.time_budget_s = p.time_budget_s;
  ep.seed = p.seed;
  ep.init_spread = 0.5;
  const double lb[3] = {-p.window_xy, -p.window_xy, -p.window_th}, ub[3] = {p.window_xy, p.window_xy, p.window_th};
  const double sxy2 = p.prior_sigma_xy * p.prior_sigma_xy, sth2 = p.prior_sigma_th * p.prior_sigma_th;
  auto pose_of = [&](const double * x) {return Pose2{centre.x + x[0], centre.y + x[1], wrapAngle(centre.th + x[2])};};
  auto cost = [&](const double * x) {
      double c = -f.score(pose_of(x), scan);
      if (use_prior) {c += p.prior_weight * ((x[0] * x[0] + x[1] * x[1]) / sxy2 + x[2] * x[2] / sth2);}
      return c;
    };
  Seeds seeds;
  seeds.add(Vec{});
  const auto & r = emra.run([&](const double * x) {return Evaluation{cost(x), 0.0};}, 3, lb, ub, ep, seeds);
  LocalResult out;
  out.pose = pose_of(r.best.data());
  out.score = f.score(out.pose, scan);
  out.inliers = f.inlierFraction(out.pose, scan);
  out.evaluations = r.evaluations;
  // covariance from the curvature of the (negative) score around the optimum
  auto curv = [&](int d, double hstep) {
      double xp[3] = {r.best[0], r.best[1], r.best[2]}, xm[3] = {r.best[0], r.best[1], r.best[2]};
      xp[d] += hstep; xm[d] -= hstep;
      const double c0 = -f.score(out.pose, scan);
      const double cp = -f.score(pose_of(xp), scan), cm = -f.score(pose_of(xm), scan);
      return (cp + cm - 2 * c0) / (hstep * hstep);
    };
  auto var = [](double c, double lo, double hi) {return std::clamp(c > 1e-6 ? 0.01 / c : hi, lo, hi);};
  out.cov_xx = var(curv(0, 0.05), 1e-4, 0.25);
  out.cov_yy = var(curv(1, 0.05), 1e-4, 0.25);
  out.cov_tt = var(curv(2, 0.05), 1e-4, 0.25);
  return out;
}

GlobalResult globalSearch(const LikelihoodField & f, const ScanPoints & scan_full, const GlobalParams & p)
{
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  GlobalResult res;
  if (f.empty() || scan_full.size() < 10) {return res;}
  const ScanPoints coarse = subsample(scan_full, p.screen_beams);

  // ---- 1. stratified screening over free space (this is the EMRA population's initialisation) ----
  std::vector<Candidate> screen;
  const int step = std::max(1, static_cast<int>(std::round(p.screen_xy_step / f.res)));
  const int nth = std::max(4, static_cast<int>(std::round(360.0 / p.screen_th_step_deg)));
  for (int j = step / 2; j < f.h; j += step) {
    for (int i = step / 2; i < f.w; i += step) {
      const double x = f.ox + (i + 0.5) * f.res, y = f.oy + (j + 0.5) * f.res;
      if (!f.freeAt(x, y, p.min_clearance)) {continue;}
      for (int t = 0; t < nth; ++t) {
        const Pose2 q{x, y, wrapAngle(-M_PI + 2 * M_PI * t / nth)};
        screen.push_back({q, f.score(q, coarse)});
        ++res.evaluations;
      }
    }
  }
  if (screen.empty()) {return res;}
  // keep the top fraction before the (more expensive) distinct-mode filter
  const size_t keep = std::min<size_t>(screen.size(), 4000);
  std::partial_sort(screen.begin(), screen.begin() + keep, screen.end(),
    [](const Candidate & a, const Candidate & b) {return a.score > b.score;});
  screen.resize(keep);
  const std::vector<Candidate> seeds = distinctModes(screen, p.distinct_xy, p.distinct_th, p.num_seeds);

  // ---- 2. EMRA refinement of every seed with the full scan ----
  std::vector<Candidate> cands;
  LocalParams lp;
  lp.window_xy = p.refine_xy;
  lp.window_th = p.refine_th;
  lp.pop = p.refine_pop;
  lp.iters = p.refine_iters;
  lp.time_budget_s = 1.0;
  for (size_t k = 0; k < seeds.size(); ++k) {
    lp.seed = p.seed + k;
    const LocalResult r = refine(f, scan_full, seeds[k].pose, lp, false);
    res.evaluations += r.evaluations;
    cands.push_back({r.pose, r.score});
  }

  // ---- 3. one global EMRA run over the whole map, centred on the best refined seed ----
  {
    std::sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) {return a.score > b.score;});
    const Pose2 c = cands.front().pose;
    const double lb[3] = {f.ox - c.x, f.oy - c.y, -M_PI};
    const double ub[3] = {f.ox + f.w * f.res - c.x, f.oy + f.h * f.res - c.y, M_PI};
    Emra emra;
    EmraParams ep;
    ep.pop_size = p.global_pop;
    ep.max_iterations = p.global_iters;
    ep.min_iterations = p.global_iters / 2;
    ep.stall_iterations = p.global_iters / 3;
    ep.time_budget_s = 2.0;
    ep.seed = p.seed + 1000;
    Seeds s;
    for (size_t k = 0; k < cands.size() && s.n < agrobot_emra_controller::kMaxSeeds; ++k) {
      Vec v{};
      v[0] = cands[k].pose.x - c.x; v[1] = cands[k].pose.y - c.y; v[2] = wrapAngle(cands[k].pose.th - c.th);
      s.add(v);
    }
    const auto & r = emra.run([&](const double * x) {
          const Pose2 q{c.x + x[0], c.y + x[1], wrapAngle(c.th + x[2])};
          if (!f.freeAt(q.x, q.y, p.min_clearance)) {return Evaluation{0.0, 1.0};}   // infeasible: not free space
          return Evaluation{-f.score(q, scan_full), 0.0};
        }, 3, lb, ub, ep, s);
    res.evaluations += r.evaluations;
    if (r.eval.violation <= 1e-9) {
      cands.push_back({Pose2{c.x + r.best[0], c.y + r.best[1], wrapAngle(c.th + r.best[2])}, -r.eval.cost});
    }
  }

  res.candidates = distinctModes(cands, p.distinct_xy, p.distinct_th, 8);
  // ---- 4. polish the leading modes equally well, so the uniqueness ratio compares like with like (a poorly
  // refined mirror pose would make an ambiguous scan look unique) ----
  LocalParams pp;
  pp.window_xy = 0.12; pp.window_th = 0.08; pp.pop = 20; pp.iters = 60; pp.time_budget_s = 1.0;
  for (size_t k = 0; k < res.candidates.size() && k < 4; ++k) {
    pp.seed = p.seed + 500 + k;
    const LocalResult r = refine(f, scan_full, res.candidates[k].pose, pp, false);
    res.evaluations += r.evaluations;
    if (r.score > res.candidates[k].score) {res.candidates[k] = {r.pose, r.score};}
  }
  res.candidates = distinctModes(res.candidates, p.distinct_xy, p.distinct_th, 8);
  const double best = res.candidates.front().score;
  const double second = res.candidates.size() > 1 ? res.candidates[1].score : 0.0;
  res.ratio = second > 1e-9 ? best / second : 1e9;
  res.ambiguous = res.ratio < p.min_ratio;
  res.ok = best >= p.min_score && !res.ambiguous;
  res.elapsed_s = std::chrono::duration<double>(clock::now() - t0).count();
  return res;
}

Attempt localizeGlobal(const LikelihoodField & f, const ScanPoints & scan, const GlobalParams & gp, const LocalParams & lp)
{
  const auto t0 = std::chrono::steady_clock::now();
  Attempt a;
  a.global = globalSearch(f, scan, gp);
  if (a.global.ok) {
    a.fix = refine(f, scan, a.global.candidates.front().pose, lp, false);
    a.accepted = true;
  }
  a.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  return a;
}

void LossDetector::configure(const LossParams & p)
{
  p_ = p;
  p_.window = std::clamp(p_.window, 1, 32);
  p_.window_count = std::clamp(p_.window_count, 1, p_.window);
  reset(0.0);
}

void LossDetector::reset(double fix_score)
{
  reference_ = fix_score;
  history_ = 0;
  in_a_row_ = 0;
}

double LossDetector::threshold() const
{
  return p_.adaptive ? std::max(p_.floor, p_.ratio * reference_) : p_.min_score;
}

LossDetector::Verdict LossDetector::update(double score, bool in_gate)
{
  Verdict v;
  v.threshold = threshold();
  v.weak = score < v.threshold || !in_gate;
  in_a_row_ = v.weak ? in_a_row_ + 1 : 0;
  if (p_.adaptive) {
    const uint32_t mask = p_.window >= 32 ? ~0u : (1u << p_.window) - 1u;
    history_ = ((history_ << 1) | (v.weak ? 1u : 0u)) & mask;
    for (uint32_t h = history_; h; h >>= 1) {v.count += static_cast<int>(h & 1u);}
    v.needed = p_.window_count;
    if (!v.weak) {reference_ += p_.reference_alpha * (score - reference_);}      // only healthy updates move it
  } else {
    v.count = in_a_row_;
    v.needed = p_.lost_scans;
  }
  v.lost = v.weak && v.count >= v.needed;
  return v;
}

std::vector<float> simulateScan(const LikelihoodField & f, const Pose2 & robot, const Pose2 & lidar_in_base,
  int n, double angle_min, double angle_inc, double max_range)
{
  std::vector<float> r(n, std::numeric_limits<float>::infinity());
  const Pose2 l = compose(robot, lidar_in_base);
  const double step = 0.5 * f.res;
  for (int k = 0; k < n; ++k) {
    const double a = l.th + angle_min + k * angle_inc, c = std::cos(a), s = std::sin(a);
    for (double d = step; d <= max_range; d += step) {
      const double x = l.x + d * c, y = l.y + d * s;
      if (x < f.ox || y < f.oy) {break;}
      const int i = static_cast<int>((x - f.ox) / f.res), j = static_cast<int>((y - f.oy) / f.res);
      if (i >= f.w || j >= f.h) {break;}
      if (f.dist()[static_cast<size_t>(j) * f.w + i] < 0.5 * f.res) {r[k] = static_cast<float>(d); break;}
    }
  }
  return r;
}

}  // namespace agrobot_emra_localization
