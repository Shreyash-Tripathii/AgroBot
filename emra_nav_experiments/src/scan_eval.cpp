// Offline localization on a bank of recorded scans (blocks L1b, L4, T1). No ROS.
//
//   emra_scan_eval --map map.pgm RES OX OY --bank bank.txt --params loc_params.txt --mode MODE --seeds N --out out.csv
//
// MODE global   : EMRA_L exactly as the node does it (localizeGlobal, the library the node links against)
//      tracking : one tracking update per scan (refine with the odometry prior around a pose 5 cm / 3 deg off)
//      ablation : the EMRA_L fitness with the optimiser swapped: EMRA, MRA, PSO, RANDOM at the same number of fitness
//                 evaluations, two variants each: "seeded" (same stratified screen, optimiser refines the seeds) and
//                 "raw" (optimiser alone over the whole map); EXHAUSTIVE = fine grid (the true optimum of the fitness).
// bank line   : id angle_min angle_inc range_min range_max lidar_x lidar_y lidar_th gt_x gt_y gt_th n r_0 .. r_n-1
// params file : key value   (the emra_localizer parameters of the live node)
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "agrobot_emra_localization/localization_core.hpp"
#include "agrobot_emra_localization/map_io.hpp"
#include "agrobot_emra_smoother/emra_optimizer.hpp"

using namespace agrobot_emra_localization;
namespace opt = agrobot_emra_smoother;
using clk = std::chrono::steady_clock;

struct Scan
{
  std::string id;
  double amin, ainc, rmin, rmax;
  Pose2 lidar, gt;
  std::vector<float> r;
};

static std::vector<Scan> loadBank(const std::string & path)
{
  std::ifstream f(path);
  std::vector<Scan> out;
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream s(line);
    Scan k;
    int n = 0;
    if (!(s >> k.id >> k.amin >> k.ainc >> k.rmin >> k.rmax >> k.lidar.x >> k.lidar.y >> k.lidar.th >> k.gt.x >> k.gt.y >> k.gt.th >> n)) {continue;}
    k.r.resize(n);
    for (int i = 0; i < n; ++i) {std::string t; s >> t; k.r[i] = (t == "inf" || t == "nan") ? INFINITY : std::stof(t);}
    out.push_back(std::move(k));
  }
  return out;
}

static std::map<std::string, double> loadParams(const std::string & path)
{
  std::ifstream f(path);
  std::map<std::string, double> m;
  std::string k;
  double v;
  while (f >> k >> v) {m[k] = v;}
  return m;
}

static double sinceMs(const clk::time_point & t) {return std::chrono::duration<double, std::milli>(clk::now() - t).count();}
static double errXY(const Pose2 & a, const Pose2 & b) {return std::hypot(a.x - b.x, a.y - b.y);}
static double errTh(const Pose2 & a, const Pose2 & b) {return std::abs(wrapAngle(a.th - b.th)) * 180 / M_PI;}

static std::vector<Candidate> screenSeeds(const LikelihoodField & f, const ScanPoints & full, const GlobalParams & p, int & evals)
{
  const ScanPoints coarse = subsample(full, p.screen_beams);
  std::vector<Candidate> all;
  const int step = std::max(1, static_cast<int>(std::round(p.screen_xy_step / f.res)));
  const int nth = std::max(4, static_cast<int>(std::round(360.0 / p.screen_th_step_deg)));
  for (int j = step / 2; j < f.h; j += step) {
    for (int i = step / 2; i < f.w; i += step) {
      const double x = f.ox + (i + 0.5) * f.res, y = f.oy + (j + 0.5) * f.res;
      if (!f.freeAt(x, y, p.min_clearance)) {continue;}
      for (int t = 0; t < nth; ++t) {
        const Pose2 q{x, y, wrapAngle(-M_PI + 2 * M_PI * t / nth)};
        all.push_back({q, f.score(q, coarse)});
        ++evals;
      }
    }
  }
  std::sort(all.begin(), all.end(), [](const Candidate & a, const Candidate & b) {return a.score > b.score;});
  std::vector<Candidate> out;
  for (const auto & c : all) {
    bool ok = true;
    for (const auto & o : out) {if (errXY(c.pose, o.pose) <= p.distinct_xy && errTh(c.pose, o.pose) <= p.distinct_th * 180 / M_PI) {ok = false; break;}}
    if (ok) {out.push_back(c);}
    if (static_cast<int>(out.size()) >= p.num_seeds) {break;}
  }
  return out;
}

struct Best {Pose2 pose; double score{-1}; int evals{0}; int evals_to_success{-1};};

// Search the window centre +- (hx, hy, hth) with the chosen optimiser and an evaluation budget.
static void searchWindow(const std::string & method, const LikelihoodField & f, const ScanPoints & s, const Pose2 & c,
  double hx, double hy, double hth, int budget, uint64_t seed, const GlobalParams & gp, const Pose2 & gt, Best & best)
{
  auto objective = [&](const double * x) {
      const Pose2 q{c.x + x[0], c.y + x[1], wrapAngle(c.th + x[2])};
      ++best.evals;
      if (!f.freeAt(q.x, q.y, gp.min_clearance)) {return opt::Evaluation{0.0, 1.0};}
      const double sc = f.score(q, s);
      if (sc > best.score) {
        best.score = sc; best.pose = q;
        if (best.evals_to_success < 0 && errXY(q, gt) < 0.10 && errTh(q, gt) < 5.0) {best.evals_to_success = best.evals;}
      }
      return opt::Evaluation{-sc, 0.0};
    };
  const std::vector<double> lb{-hx, -hy, -hth}, ub{hx, hy, hth};
  if (method == "RANDOM") {
    std::mt19937_64 g(seed);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (int k = 0; k < budget; ++k) {
      double x[3];
      for (int d = 0; d < 3; ++d) {x[d] = lb[d] + u(g) * (ub[d] - lb[d]);}
      objective(x);
    }
    return;
  }
  opt::EmraParams p;
  p.method = method == "MRA" ? opt::Method::kMra : method == "PSO" ? opt::Method::kPso : opt::Method::kEmra;
  p.pop_size = std::min(40, std::max(8, budget / 20));
  p.max_iterations = std::max(2, budget / p.pop_size - 1);
  p.stall_iterations = p.max_iterations;            // the whole budget is spent: equal evaluations for every method
  p.min_iterations = 2;
  p.adaptive_iterations = false;
  p.max_time_s = 30.0;
  p.num_threads = 1;
  p.seed = seed ? seed : 1;
  opt::emraOptimize(objective, lb, ub, p, {{0.0, 0.0, 0.0}}, []() {return false;});
}

static Best ablate(const std::string & method, const std::string & variant, const LikelihoodField & f, const ScanPoints & s,
  const GlobalParams & gp, int budget, uint64_t seed, const Pose2 & gt)
{
  Best best;
  if (variant == "raw") {
    const Pose2 c{f.ox + 0.5 * f.w * f.res, f.oy + 0.5 * f.h * f.res, 0.0};
    searchWindow(method, f, s, c, 0.5 * f.w * f.res, 0.5 * f.h * f.res, M_PI, budget, seed, gp, gt, best);
    return best;
  }
  int screen_evals = 0;
  const auto seeds = screenSeeds(f, s, gp, screen_evals);
  const int each = std::max(40, (budget - screen_evals) / std::max<int>(1, static_cast<int>(seeds.size())));
  for (size_t k = 0; k < seeds.size(); ++k) {
    searchWindow(method, f, s, seeds[k].pose, gp.refine_xy, gp.refine_xy, gp.refine_th, each, seed * 100 + k, gp, gt, best);
  }
  if (best.evals_to_success >= 0) {best.evals_to_success += screen_evals;}
  best.evals += screen_evals;
  return best;
}

static Best exhaustive(const LikelihoodField & f, const ScanPoints & s, const GlobalParams & gp, double & second)
{
  const int nth = 180;
  std::vector<std::pair<int, int>> cells;
  for (int j = 0; j < f.h; ++j) {
    for (int i = 0; i < f.w; ++i) {
      if (f.freeAt(f.ox + (i + 0.5) * f.res, f.oy + (j + 0.5) * f.res, gp.min_clearance)) {cells.push_back({i, j});}
    }
  }
  std::vector<float> sc(cells.size() * nth);
  auto pose = [&](size_t k) {
      return Pose2{f.ox + (cells[k / nth].first + 0.5) * f.res, f.oy + (cells[k / nth].second + 0.5) * f.res,
        wrapAngle(-M_PI + 2 * M_PI * (k % nth) / nth)};
    };
  const unsigned T = std::max(1u, std::thread::hardware_concurrency());
  std::vector<std::thread> th;
  for (unsigned t = 0; t < T; ++t) {
    th.emplace_back([&, t]() {for (size_t k = t; k < sc.size(); k += T) {sc[k] = static_cast<float>(f.score(pose(k), s));}});
  }
  for (auto & x : th) {x.join();}
  Best b;
  b.evals = static_cast<int>(sc.size());
  if (sc.empty()) {return b;}
  const size_t bi = std::max_element(sc.begin(), sc.end()) - sc.begin();
  b.pose = pose(bi);
  b.score = sc[bi];
  second = 0.0;                                           // best score outside the winning mode: near-ties
  for (size_t k = 0; k < sc.size(); ++k) {
    if (sc[k] <= second) {continue;}
    const Pose2 q = pose(k);
    if (errXY(q, b.pose) > gp.distinct_xy || errTh(q, b.pose) > gp.distinct_th * 180 / M_PI) {second = sc[k];}
  }
  return b;
}

int main(int argc, char ** argv)
{
  std::string pgm, bank, params, mode = "global", out, methods = "EMRA,MRA,PSO,RANDOM,EXHAUSTIVE";
  double res = 0.05, ox = 0, oy = 0;
  int seeds = 5, limit = 0, retries = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() {return std::string(argv[++i]);};
    if (a == "--map") {pgm = next(); res = std::stod(next()); ox = std::stod(next()); oy = std::stod(next());}
    else if (a == "--bank") {bank = next();}
    else if (a == "--params") {params = next();}
    else if (a == "--mode") {mode = next();}
    else if (a == "--seeds") {seeds = std::stoi(next());}
    else if (a == "--limit") {limit = std::stoi(next());}
    else if (a == "--methods") {methods = next();}
    else if (a == "--out") {out = next();}
    else {std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2;}
  }
  (void)retries;
  OccMap m;
  if (!loadPgmMap(pgm, res, ox, oy, m)) {std::fprintf(stderr, "cannot read map %s\n", pgm.c_str()); return 2;}
  auto P = loadParams(params);
  auto get = [&](const std::string & k, double def) {return P.count(k) ? P[k] : def;};
  LikelihoodField f;
  f.build(m.w, m.h, m.res, m.ox, m.oy, m.data.data(), get("sigma_hit", 0.1), get("max_field_dist", 0.5));
  GlobalParams gp;
  gp.screen_xy_step = get("global.screen_xy_step", gp.screen_xy_step);
  gp.screen_th_step_deg = get("global.screen_th_step_deg", gp.screen_th_step_deg);
  gp.screen_beams = static_cast<int>(get("global.screen_beams", gp.screen_beams));
  gp.min_clearance = get("global.min_clearance", gp.min_clearance);
  gp.num_seeds = static_cast<int>(get("global.num_seeds", gp.num_seeds));
  gp.min_score = get("global.min_score", gp.min_score);
  gp.min_ratio = get("global.min_ratio", gp.min_ratio);
  LocalParams lp;
  lp.window_xy = get("track.window_xy", lp.window_xy);
  lp.window_th = get("track.window_th", lp.window_th);
  lp.pop = static_cast<int>(get("track.pop", lp.pop));
  lp.iters = static_cast<int>(get("track.iters", lp.iters));
  lp.prior_weight = get("track.prior_weight", lp.prior_weight);
  lp.prior_sigma_xy = get("track.prior_sigma_xy", lp.prior_sigma_xy);
  lp.prior_sigma_th = get("track.prior_sigma_th", lp.prior_sigma_th);
  const int max_beams = static_cast<int>(get("max_beams", 180));
  const double rmin = get("range_min", 0.15), rmax = get("range_max", 8.0);

  std::vector<Scan> scans = loadBank(bank);
  if (limit > 0 && static_cast<int>(scans.size()) > limit) {scans.resize(limit);}
  FILE * o = std::fopen(out.c_str(), "w");
  if (!o) {std::fprintf(stderr, "cannot write %s\n", out.c_str()); return 2;}
  std::fprintf(o, "scan,method,variant,seed,accepted,score,ratio,x,y,th,err_xy_m,err_yaw_deg,evals,evals_to_success,time_ms\n");
  auto row = [&](const Scan & k, const std::string & me, const std::string & va, int seed, int acc, double score, double ratio,
      const Pose2 & p, int evals, int ets, double ms) {
      std::fprintf(o, "%s,%s,%s,%d,%d,%.5f,%.4f,%.4f,%.4f,%.5f,%.4f,%.3f,%d,%d,%.3f\n", k.id.c_str(), me.c_str(), va.c_str(), seed,
        acc, score, std::min(ratio, 1e6), p.x, p.y, p.th, errXY(p, k.gt), errTh(p, k.gt), evals, ets, ms);
    };
  for (const Scan & k : scans) {
    const ScanPoints pts = makeScanPoints(k.r.data(), static_cast<int>(k.r.size()), k.amin, k.ainc,
        std::max(rmin, k.rmin), std::min(rmax, k.rmax), k.lidar, max_beams);
    if (pts.size() < 30) {continue;}
    if (mode == "global") {
      for (int s = 1; s <= seeds; ++s) {
        gp.seed = s;
        const Attempt a = localizeGlobal(f, pts, gp, lp);
        const Pose2 p = a.accepted ? a.fix.pose : (a.global.candidates.empty() ? Pose2{} : a.global.candidates.front().pose);
        row(k, "EMRA_L", "pipeline", s, a.accepted, a.accepted ? a.fix.score : (a.global.candidates.empty() ? 0 : a.global.candidates.front().score),
          a.global.ratio, p, a.global.evaluations + a.fix.evaluations, -1, a.elapsed_s * 1e3);
      }
    } else if (mode == "tracking") {
      for (int s = 1; s <= seeds; ++s) {
        std::mt19937 g(s);
        std::normal_distribution<double> n(0.0, 1.0);
        const Pose2 prior{k.gt.x + 0.035 * n(g), k.gt.y + 0.035 * n(g), k.gt.th + 0.05 * n(g)};
        lp.seed = s;
        const auto t0 = clk::now();
        const LocalResult r = refine(f, pts, prior, lp, true);
        row(k, "EMRA_L", "tracking", s, 1, r.score, 0, r.pose, r.evaluations, -1, sinceMs(t0));
      }
    } else {
      // budget = what the live pipeline spends on this scan (seed 1)
      gp.seed = 1;
      const GlobalResult ref = globalSearch(f, pts, gp);
      const int budget = ref.evaluations;
      std::istringstream ms(methods);
      std::string me;
      while (std::getline(ms, me, ',')) {
        if (me == "EXHAUSTIVE") {
          const auto t0 = clk::now();
          double second = 0.0;
          const Best b = exhaustive(f, pts, gp, second);
          row(k, me, "grid", 0, 1, b.score, second > 1e-9 ? b.score / second : 1e9, b.pose, b.evals, -1, sinceMs(t0));
          continue;
        }
        for (const char * va : {"seeded", "raw"}) {
          for (int s = 1; s <= seeds; ++s) {
            const auto t0 = clk::now();
            const Best b = ablate(me, va, f, pts, gp, budget, s, k.gt);
            row(k, me, va, s, 1, b.score, 0, b.pose, b.evals, b.evals_to_success, sinceMs(t0));
          }
        }
      }
    }
    std::fflush(o);
  }
  std::fclose(o);
  std::printf("%zu scans -> %s\n", scans.size(), out.c_str());
  return 0;
}
