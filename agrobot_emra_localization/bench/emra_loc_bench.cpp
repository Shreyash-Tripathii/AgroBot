// Offline benchmark of the EMRA localizer core (no ROS):
//   emra_loc_bench [--data DIR] [--trials 20] [--out DIR]
// 1. the real Pi room map + scan: global fix (time, pose vs AMCL)
// 2. synthetic maps: random true poses -> global search success / ambiguous / WRONG rate and time
// 3. tracking along a synthetic trajectory with drifting odometry: error and time per update
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>

#include "agrobot_emra_localization/localization_core.hpp"
#include "agrobot_emra_localization/map_io.hpp"

using namespace agrobot_emra_localization;

int main(int argc, char ** argv)
{
  std::string data = DATA_DIR, out;
  int trials = 20;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--data")) {data = argv[i + 1];}
    else if (!std::strcmp(argv[i], "--trials")) {trials = std::atoi(argv[i + 1]);}
    else if (!std::strcmp(argv[i], "--out")) {out = argv[i + 1];}
  }
  const Pose2 lidar{0.1, 0.0, 0.0};
  FILE * csv = out.empty() ? nullptr : std::fopen((out + "/global.csv").c_str(), "w");
  if (csv) {std::fprintf(csv, "map,trial,true_x,true_y,true_th,est_x,est_y,est_th,err_m,err_deg,ok,ambiguous,ratio,score,ms,evals\n");}

  // ---- 1. real room ----
  {
    OccMap m;
    if (loadPgmMap(data + "/room_map.pgm", 0.05, -4.562791, -7.721363, m)) {
      LikelihoodField f;
      f.build(m.w, m.h, m.res, m.ox, m.oy, m.data.data());
      std::ifstream in(data + "/room_scan.txt");
      double amin, ainc; int n;
      in >> amin >> ainc >> n;
      std::vector<float> r(n);
      for (int i = 0; i < n; ++i) {std::string t; in >> t; r[i] = t == "inf" ? INFINITY : std::stof(t);}
      Pose2 amcl; in >> amcl.x >> amcl.y >> amcl.th;
      const ScanPoints s = makeScanPoints(r.data(), n, amin, ainc, 0.15, 8.0, lidar, 180);
      const GlobalResult g = globalSearch(f, s, GlobalParams{});
      const Pose2 b = g.candidates.front().pose;
      std::printf("[real room] fix %s in %.0f ms (%d evals): (%.3f, %.3f, %.1f deg) score %.3f ratio %.2f | AMCL (%.3f, %.3f, %.1f deg) -> %.3f m, %.1f deg apart\n",
        g.ok ? "OK" : "NOT ok", g.elapsed_s * 1e3, g.evaluations, b.x, b.y, b.th * 180 / M_PI, g.candidates.front().score,
        g.ratio, amcl.x, amcl.y, amcl.th * 180 / M_PI, std::hypot(b.x - amcl.x, b.y - amcl.y),
        std::abs(wrapAngle(b.th - amcl.th)) * 180 / M_PI);
    } else {
      std::printf("[real room] data not found in %s\n", data.c_str());
    }
  }

  // ---- 2. synthetic maps: random poses ----
  struct M {const char * name; OccMap m;};
  std::vector<M> maps = {
    {"asym_room_7x5", boxMap(7.0, 5.0, {{{1.0, 3.5, 1.6, 4.2}}, {{4.5, 0.0, 5.0, 1.6}}, {{5.8, 3.0, 7.0, 3.3}}})},
    {"cluttered_10x8", boxMap(10.0, 8.0, {{{1.0, 1.0, 1.4, 1.4}}, {{3.0, 5.0, 3.6, 5.3}}, {{6.0, 2.0, 6.3, 4.0}}, {{8.0, 6.0, 9.0, 6.4}},
      {{4.5, 0.0, 4.8, 2.0}}, {{0.0, 6.0, 1.5, 6.3}}})},
    {"symmetric_6x4", boxMap(6.0, 4.0, {})}};
  std::mt19937 g(7);
  for (const M & mm : maps) {
    LikelihoodField f;
    f.build(mm.m.w, mm.m.h, mm.m.res, mm.m.ox, mm.m.oy, mm.m.data.data());
    int ok = 0, amb = 0, wrong = 0;
    double tsum = 0.0, tmax = 0.0;
    std::uniform_real_distribution<double> ux(0.4, mm.m.w * mm.m.res - 1.4), uy(0.4, mm.m.h * mm.m.res - 1.4), ut(-M_PI, M_PI);
    std::normal_distribution<float> nz(0.0f, 0.01f);
    for (int t = 0; t < trials; ++t) {
      Pose2 truth;
      do {truth = {ux(g), uy(g), ut(g)};} while (!f.freeAt(truth.x, truth.y, 0.25));
      std::vector<float> r = simulateScan(f, truth, lidar, 1080, -M_PI, 2 * M_PI / 1080, 8.0);
      for (float & v : r) {if (std::isfinite(v)) {v += nz(g);}}
      const ScanPoints s = makeScanPoints(r.data(), 1080, -M_PI, 2 * M_PI / 1080, 0.15, 8.0, lidar, 180);
      GlobalParams gp; gp.seed = 1 + t;
      const GlobalResult res = globalSearch(f, s, gp);
      const Pose2 b = res.candidates.empty() ? Pose2{} : res.candidates.front().pose;
      const double e = std::hypot(b.x - truth.x, b.y - truth.y), ea = std::abs(wrapAngle(b.th - truth.th)) * 180 / M_PI;
      const bool good = e < 0.10 && ea < 3.0;
      if (res.ok && good) {++ok;} else if (res.ok) {++wrong;} else {++amb;}
      tsum += res.elapsed_s; tmax = std::max(tmax, res.elapsed_s);
      if (csv) {
        std::fprintf(csv, "%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%d,%d,%.3f,%.3f,%.1f,%d\n", mm.name, t, truth.x, truth.y,
          truth.th, b.x, b.y, b.th, e, ea, res.ok, res.ambiguous, res.ratio,
          res.candidates.empty() ? 0.0 : res.candidates.front().score, res.elapsed_s * 1e3, res.evaluations);
      }
    }
    std::printf("[%s] %d trials: correct fix %d, refused (ambiguous/low score) %d, WRONG fix %d | time mean %.0f ms, max %.0f ms\n",
      mm.name, trials, ok, amb, wrong, tsum / trials * 1e3, tmax * 1e3);
  }

  // ---- 3. tracking ----
  {
    const OccMap m = maps[1].m;
    LikelihoodField f;
    f.build(m.w, m.h, m.res, m.ox, m.oy, m.data.data());
    Pose2 truth{2.0, 3.0, 0.0}, est = truth, odom{}, odom_prev{};
    std::normal_distribution<double> n(0.0, 1.0);
    double emax = 0.0, esum = 0.0, amax = 0.0, tmax = 0.0, tsum = 0.0;
    const int N = 300;
    for (int k = 0; k < N; ++k) {
      const double v = 0.05, w = std::sin(k * 0.03) * 0.08;
      truth = compose(truth, Pose2{v, 0.0, w});
      if (!f.freeAt(truth.x, truth.y, 0.2)) {truth = compose(truth, Pose2{0.0, 0.0, 0.8});}
      odom = compose(odom, Pose2{v * 1.05 + 0.002 * n(g), 0.0, w + 0.004 + 0.002 * n(g)});
      const Pose2 pred = compose(est, between(odom_prev, odom));
      odom_prev = odom;
      std::vector<float> r = simulateScan(f, truth, lidar, 1080, -M_PI, 2 * M_PI / 1080, 8.0);
      const ScanPoints s = makeScanPoints(r.data(), 1080, -M_PI, 2 * M_PI / 1080, 0.15, 8.0, lidar, 180);
      LocalParams lp; lp.seed = 1 + k;
      const auto t0 = std::chrono::steady_clock::now();
      const LocalResult res = refine(f, s, pred, lp, true);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      tsum += ms; tmax = std::max(tmax, ms);
      est = res.pose;
      const double e = std::hypot(est.x - truth.x, est.y - truth.y);
      emax = std::max(emax, e); esum += e; amax = std::max(amax, std::abs(wrapAngle(est.th - truth.th)) * 180 / M_PI);
    }
    std::printf("[tracking] %d updates with 5%% odometry scale error + heading drift: position error mean %.3f m, max %.3f m, "
      "heading max %.2f deg | update time mean %.2f ms, max %.2f ms\n", N, esum / N, emax, amax, tsum / N, tmax);
  }
  if (csv) {std::fclose(csv);}
  return 0;
}
