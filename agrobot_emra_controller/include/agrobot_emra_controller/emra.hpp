#pragma once
// Enhanced Mud Ring Algorithm (Ali & Ameen, "A Performance-Driven Enhancement of the Mud Ring Algorithm
// for Global Optimization Challenges", KJAR 2025) - ROS-free, allocation-free in the loop, single thread.
//
// Follows Algorithm 2 of the paper: K schedule Eqs. 7-9 (early exploration / balanced / exploitation),
// exploration move Eq. 3 (|K| >= 1), mud-ring move Eqs. 4-6 (|K| < 1), boundary penalty Eq. 10.
// Items the paper leaves open: the velocity V (here V = K*V + U*(D_rnd - D)), constraint handling beyond
// the Eq. 10 penalty (Deb's feasibility rules) and per-individual greedy selection.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>

namespace agrobot_emra_controller
{

constexpr int kMaxDim = 16;
constexpr int kMaxPop = 48;
constexpr int kMaxSeeds = 8;

using Vec = std::array<double, kMaxDim>;

struct Evaluation
{
  double cost{0.0};        // objective (minimise)
  double violation{0.0};   // 0 == feasible
};

// Deb's rules: feasible beats infeasible; two feasible -> lower cost; two infeasible -> lower violation.
inline bool better(const Evaluation & a, const Evaluation & b)
{
  const bool fa = a.violation <= 1e-9, fb = b.violation <= 1e-9;
  if (fa && fb) {return a.cost < b.cost;}
  if (fa != fb) {return fa;}
  return a.violation < b.violation;
}

struct EmraParams
{
  int pop_size{24};
  int max_iterations{60};      // upper limit for T_max
  int min_iterations{6};       // lower limit for the adaptive T_max
  int stall_iterations{15};    // stop when the leader has not improved
  double time_budget_s{0.02};  // hard wall-clock budget (checked after every iteration)
  uint64_t seed{1};
  double v_max_frac{0.2};      // |V| <= v_max_frac * (ub - lb)
  double phase1_noise{0.1};    // Eq. 7 Gaussian noise factor
  double init_spread{0.4};     // random individuals start within this fraction of the bounds
  double bound_penalty{1.0};   // weight of Eq. 10
};

struct Seeds
{
  std::array<Vec, kMaxSeeds> x{};
  int n{0};
  void add(const Vec & v) {if (n < kMaxSeeds) {x[n++] = v;}}
};

struct EmraResult
{
  Vec best{};
  Evaluation eval;
  int iterations{0};
  int evaluations{0};
  double elapsed_s{0.0};
  int t_max{0};
  int initial_best{-1};        // index of the best initial individual (< seeds.n: a seed won the start)
};

class Emra
{
public:
  // f(const double * x) -> Evaluation. Seeds are inserted verbatim as the first individuals.
  template<class F>
  const EmraResult & run(
    F && f, int dim, const double * lb, const double * ub, const EmraParams & p, const Seeds & seeds)
  {
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    auto elapsed = [&]() {return std::chrono::duration<double>(clock::now() - t0).count();};
    rng_.seed(p.seed);
    const int P = std::clamp(p.pop_size, 4, kMaxPop);
    dim = std::clamp(dim, 1, kMaxDim);
    res_ = EmraResult{};
    for (int j = 0; j < dim; ++j) {vmax_[j] = p.v_max_frac * (ub[j] - lb[j]);}

    // ---- initial population: seeds first, then random individuals around 0 ----
    for (int i = 0; i < P; ++i) {
      for (int j = 0; j < dim; ++j) {
        double v;
        if (i < seeds.n) {v = std::clamp(seeds.x[i][j], lb[j], ub[j]);}
        else {v = std::clamp(p.init_spread * (lb[j] + U() * (ub[j] - lb[j])), lb[j], ub[j]);}
        X_[i][j] = v;
        V_[i][j] = 0.0;
      }
      E_[i] = f(X_[i].data());
      ++res_.evaluations;
    }
    int lead = 0;
    for (int i = 1; i < P; ++i) {if (better(E_[i], E_[lead])) {lead = i;}}
    res_.initial_best = lead;
    int t_max = std::clamp(p.max_iterations, 1, 100000);
    int stall = 0;
    int t = 0;
    double it_time = 0.0;
    while (t < t_max) {
      const auto ti = clock::now();
      const double tau = static_cast<double>(t) / t_max;
      const double a = 2.0 * (1.0 - tau);                                  // Eq. 2
      const Vec leader = X_[lead];
      for (int i = 0; i < P; ++i) {
        double pen = 0.0;
        int rnd = static_cast<int>(U() * P);
        if (rnd >= P) {rnd = P - 1;}
        for (int j = 0; j < dim; ++j) {
          const double r = U();
          double K;
          if (tau < 0.3) {K = (2.0 * a * r - a) * (1.0 - tau) + p.phase1_noise * N();   // Eq. 7
          } else if (tau < 0.7) {K = (2.0 * a * r - a) * std::exp(-tau / 10.0);          // Eq. 8
          } else {K = 0.5 * (2.0 * a * r - a);}                                          // Eq. 9
          K = std::clamp(K, -2.0, 2.0);
          const double C = 2.0 * U();                                                    // Eq. 6
          const double l = U();
          double nv;
          if (std::abs(K) >= 1.0) {                                                      // exploration, Eq. 3
            double v = K * V_[i][j] + U() * (X_[rnd][j] - X_[i][j]);
            v = std::clamp(v, -vmax_[j], vmax_[j]);
            Vn_[i][j] = v;
            nv = X_[i][j] + v;
          } else {                                                                       // mud ring, Eqs. 4-5
            const double A = std::abs(C * leader[j] - X_[i][j]);
            nv = leader[j] * std::sin(2.0 * M_PI * l) - K * A;
            Vn_[i][j] = V_[i][j];
          }
          const double over = std::max(0.0, nv - ub[j]), under = std::max(0.0, lb[j] - nv);
          pen += over * over + under * under;                                            // Eq. 10
          Xn_[i][j] = std::clamp(nv, lb[j], ub[j]);
        }
        En_[i] = f(Xn_[i].data());
        En_[i].cost += p.bound_penalty * pen;
        ++res_.evaluations;
      }
      for (int i = 0; i < P; ++i) {
        if (!better(E_[i], En_[i])) {X_[i] = Xn_[i]; E_[i] = En_[i]; V_[i] = Vn_[i];}   // greedy selection
      }
      const Evaluation old = E_[lead];
      for (int i = 0; i < P; ++i) {if (better(E_[i], E_[lead])) {lead = i;}}
      stall = better(E_[lead], old) ? 0 : stall + 1;
      ++t;
      it_time += std::chrono::duration<double>(clock::now() - ti).count();
      if (t == 1 || t == 3) {            // adaptive T_max: the K schedule must complete inside the budget
        const double per = it_time / t;
        const int fit = static_cast<int>((p.time_budget_s - elapsed()) / std::max(per, 1e-7)) + t;
        t_max = std::clamp(fit, p.min_iterations, p.max_iterations);
      }
      if (stall >= p.stall_iterations) {break;}
      if (elapsed() >= p.time_budget_s) {break;}
    }
    res_.iterations = t;
    res_.t_max = t_max;
    res_.best = X_[lead];
    res_.eval = E_[lead];
    res_.elapsed_s = elapsed();
    return res_;
  }

private:
  double U() {return uni_(rng_);}
  double N() {return nrm_(rng_);}
  std::mt19937_64 rng_;
  std::uniform_real_distribution<double> uni_{0.0, 1.0};
  std::normal_distribution<double> nrm_{0.0, 1.0};
  std::array<Vec, kMaxPop> X_{}, V_{}, Xn_{}, Vn_{};
  std::array<Evaluation, kMaxPop> E_{}, En_{};
  Vec vmax_{};
  EmraResult res_;
};

}  // namespace agrobot_emra_controller
