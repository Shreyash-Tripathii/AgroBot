// Per-cycle timing + closed-loop behaviour of the EMRA controller core on synthetic worlds (no ROS).
//   emra_ctrl_bench [--budget-ms 20] [--pop 24] [--repeats 3] [--out DIR]
// Writes DIR/summary.csv (one row per scenario) and DIR/cycles.csv (one row per control cycle).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>

#include "agrobot_emra_controller/scenarios.hpp"

using namespace agrobot_emra_controller;

int main(int argc, char ** argv)
{
  double budget = 20.0;
  int pop = 24, repeats = 3;
  std::string out;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--budget-ms")) {budget = std::atof(argv[i + 1]);}
    else if (!std::strcmp(argv[i], "--pop")) {pop = std::atoi(argv[i + 1]);}
    else if (!std::strcmp(argv[i], "--repeats")) {repeats = std::atoi(argv[i + 1]);}
    else if (!std::strcmp(argv[i], "--out")) {out = argv[i + 1];}
  }
  CoreParams cp;
  cp.emra.time_budget_s = budget * 1e-3;
  cp.emra.pop_size = pop;
  std::ofstream sum, cyc;
  if (!out.empty()) {
    sum.open(out + "/summary.csv");
    cyc.open(out + "/cycles.csv");
    sum << "scenario,repeat,budget_ms,pop,reached,collisions,steps,sim_time_s,p50_ms,p95_ms,p99_ms,max_ms,opt_p99_ms,mean_iter,warm_frac,min_clearance_m,over_budget_pct,xtrack_mean_m,xtrack_max_m\n";
    cyc << "scenario,repeat,step,total_ms,opt_ms\n";
  }
  std::printf("%-12s %3s %7s %5s %6s %7s %7s %7s %7s %6s %6s\n", "scenario", "rep", "reached", "coll", "steps",
    "p50ms", "p95ms", "p99ms", "maxms", "iter", "over%");
  const std::vector<World> worlds = {makeOpen(), makeBox(), makeBend(), makeCorridor(), makeClutter(3), makeClutter(11), makeBoxStale()};
  int bad = 0;
  for (const World & w : worlds) {
    for (int rep = 0; rep < repeats; ++rep) {
      cp.emra.seed = 1 + rep;
      RunStats s = runClosedLoop(w, cp);
      const double p50 = percentile(s.total_ms, 0.5), p95 = percentile(s.total_ms, 0.95);
      const double p99 = percentile(s.total_ms, 0.99), mx = percentile(s.total_ms, 1.0);
      int over = 0;
      for (double t : s.total_ms) {if (t > 50.0) {++over;}}
      const double overp = s.total_ms.empty() ? 0.0 : 100.0 * over / s.total_ms.size();
      std::printf("%-12s %3d %7s %5d %6d %7.2f %7.2f %7.2f %7.2f %6.1f %6.2f\n", s.scenario.c_str(), rep,
        s.reached ? "yes" : "NO", s.collisions, s.steps, p50, p95, p99, mx, s.mean_iterations, overp);
      const double xmean = s.steps ? s.sum_xtrack / s.steps : 0.0;
      std::printf("%-12s     xtrack %.3f / %.3f   time %.1f s\n", "", xmean, s.max_xtrack, s.sim_time_s);
      if (s.collisions || (!s.reached && s.scenario != "box_on_path")) {++bad;}
      if (sum.is_open()) {
        sum << s.scenario << ',' << rep << ',' << budget << ',' << pop << ',' << s.reached << ',' << s.collisions << ','
            << s.steps << ',' << s.sim_time_s << ',' << p50 << ',' << p95 << ',' << p99 << ',' << mx << ','
            << percentile(s.opt_ms, 0.99) << ',' << s.mean_iterations << ',' << s.warm_fraction << ','
            << s.min_clearance << ',' << overp << ',' << xmean << ',' << s.max_xtrack << '\n';
        for (size_t k = 0; k < s.total_ms.size(); ++k) {
          cyc << s.scenario << ',' << rep << ',' << k << ',' << s.total_ms[k] << ',' << s.opt_ms[k] << '\n';
        }
      }
    }
  }
  std::printf("%s\n", bad ? "RESULT: some runs did not reach the goal or collided" : "RESULT: all runs reached the goal without collision");
  return bad ? 1 : 0;
}
