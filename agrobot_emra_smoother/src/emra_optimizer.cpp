#include "agrobot_emra_smoother/emra_optimizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <thread>

namespace agrobot_emra_smoother
{

EmraResult emraOptimize(
  const ObjectiveFn & f, const std::vector<double> & lb, const std::vector<double> & ub,
  const EmraParams & p, const std::vector<std::vector<double>> & seeds,
  const std::function<bool()> & cancel)
{
  using clock = std::chrono::steady_clock;
  const auto t_start = clock::now();
  auto elapsed = [&]() {return std::chrono::duration<double>(clock::now() - t_start).count();};

  const int dim = static_cast<int>(lb.size());
  const int P = std::max(4, p.pop_size);
  std::mt19937_64 rng(p.seed ? p.seed : std::random_device{}());
  std::uniform_real_distribution<double> U(0.0, 1.0);
  std::normal_distribution<double> N01(0.0, 1.0);

  std::vector<std::vector<double>> X(P, std::vector<double>(dim)), V(P, std::vector<double>(dim));
  std::vector<double> vmax(dim);
  for (int j = 0; j < dim; ++j) {vmax[j] = p.v_max_frac * (ub[j] - lb[j]);}

  for (int i = 0; i < P; ++i) {
    for (int j = 0; j < dim; ++j) {
      const double c = 0.5 * (lb[j] + ub[j]), hw = 0.5 * (ub[j] - lb[j]) * p.init_spread;
      X[i][j] = (i < static_cast<int>(seeds.size())) ? seeds[i][j] : c + (2.0 * U(rng) - 1.0) * hw;
      V[i][j] = (2.0 * U(rng) - 1.0) * vmax[j];
    }
  }

  EmraResult R;
  std::vector<Evaluation> E(P);

  auto evalBatch = [&](const std::vector<std::vector<double>> & pts, std::vector<Evaluation> & out) {
      const int n = static_cast<int>(pts.size());
      const int T = std::max(1, std::min(p.num_threads, n));
      if (T == 1) {
        for (int i = 0; i < n; ++i) {out[i] = f(pts[i].data());}
      } else {
        std::vector<std::thread> th;
        auto work = [&](int a, int b) {for (int i = a; i < b; ++i) {out[i] = f(pts[i].data());}};
        const int chunk = (n + T - 1) / T;
        for (int k = 1; k < T; ++k) {th.emplace_back(work, k * chunk, std::min(n, (k + 1) * chunk));}
        work(0, std::min(n, chunk));
        for (auto & t : th) {t.join();}
      }
      R.evaluations += n;
    };

  const auto t_eval0 = clock::now();
  evalBatch(X, E);
  const double t_pop = std::chrono::duration<double>(clock::now() - t_eval0).count();

  int best_i = 0;
  for (int i = 1; i < P; ++i) {if (better(E[i], E[best_i])) {best_i = i;}}
  std::vector<double> leader = X[best_i];
  Evaluation leader_e = E[best_i];

  int Tmax = p.max_iterations;
  if (p.adaptive_iterations && t_pop > 0.0) {
    const int fit = static_cast<int>((p.max_time_s - elapsed()) / (1.25 * t_pop));
    Tmax = std::clamp(fit, p.min_iterations, p.max_iterations);
  }

  std::vector<std::vector<double>> Xn(P, std::vector<double>(dim));
  std::vector<double> pen(P);
  std::vector<Evaluation> En(P);
  int stall = 0;
  const double TWO_PI = 6.283185307179586;
  const bool standard = p.method == Method::kEmra || p.method == Method::kMra;   // MRA-family update
  // PSO personal bests
  std::vector<std::vector<double>> PB;
  std::vector<Evaluation> PE;
  if (p.method == Method::kPso) {PB = X; PE = E;}
  R.t_max = Tmax;
  R.history.push_back(leader_e.cost);

  int t = 0;
  for (; t < Tmax; ++t) {
    if (cancel && cancel()) {R.cancelled = true; break;}
    if (elapsed() > p.max_time_s) {break;}
    const double tt = static_cast<double>(t) / Tmax;
    const double a = 2.0 * (1.0 - tt);                       // Eq. 2 (also WOA / GWO "a")

    // GWO: the three best wolves of the current population (alpha, beta, delta)
    int gi[3] = {0, 0, 0};
    if (p.method == Method::kGwo) {
      std::vector<int> idx(P);
      for (int i = 0; i < P; ++i) {idx[i] = i;}
      std::partial_sort(idx.begin(), idx.begin() + 3, idx.end(), [&](int x, int y) {return better(E[x], E[y]);});
      for (int k = 0; k < 3; ++k) {gi[k] = idx[k];}
    }

    for (int i = 0; i < P; ++i) {
      pen[i] = 0.0;
      if (standard) {
        const double l = U(rng);
        int rnd = static_cast<int>(U(rng) * P) % P;
        if (rnd == i) {rnd = (rnd + 1) % P;}
        double bp = 0.0;
        for (int j = 0; j < dim; ++j) {
          const double r = U(rng);
          double K;
          if (p.k_mra || p.method == Method::kMra) {         // MRA Eq. 1: K = 2ar - a
            K = 2.0 * a * r - a;
          } else if (tt < 0.3) {                             // Eq. 7  (early exploration)
            K = (2.0 * a * r - a) * (1.0 - tt) + p.phase1_noise * N01(rng);
          } else if (tt < 0.7) {                             // Eq. 8  (balanced)
            K = (2.0 * a * r - a) * std::exp(-tt / 10.0);
          } else {                                           // Eq. 9  (exploitation)
            K = 0.5 * (2.0 * a * r - a);
          }
          K = std::clamp(K, -2.0, 2.0);
          const double C = 2.0 * U(rng);                     // Eq. 6
          double nv;
          if (std::abs(K) >= 1.0) {                          // exploration: Eq. 3, D = D + V
            double v = K * V[i][j] + U(rng) * (X[rnd][j] - X[i][j]);
            v = std::clamp(v, -vmax[j], vmax[j]);
            V[i][j] = v;
            nv = X[i][j] + v;
          } else {                                           // exploitation: Eqs. 4-5
            const double A = std::abs(C * leader[j] - X[i][j]);
            nv = leader[j] * std::sin(TWO_PI * l) - K * A;
          }
          // Eq. 10 bound penalty (pre-clamp), then clamp (Algorithm 2 line 21)
          bp += std::pow(std::max(0.0, nv - ub[j]), 2) + std::pow(std::max(0.0, lb[j] - nv), 2);
          Xn[i][j] = std::clamp(nv, lb[j], ub[j]);
        }
        pen[i] = bp;
      } else if (p.method == Method::kPso) {
        for (int j = 0; j < dim; ++j) {
          double v = p.pso_w * V[i][j] + p.pso_c1 * U(rng) * (PB[i][j] - X[i][j]) +
            p.pso_c2 * U(rng) * (leader[j] - X[i][j]);
          v = std::clamp(v, -vmax[j], vmax[j]);
          V[i][j] = v;
          Xn[i][j] = std::clamp(X[i][j] + v, lb[j], ub[j]);
        }
      } else if (p.method == Method::kGwo) {
        for (int j = 0; j < dim; ++j) {
          double sum = 0.0;
          for (int k = 0; k < 3; ++k) {
            const double A = 2.0 * a * U(rng) - a, C = 2.0 * U(rng);
            const double lj = X[gi[k]][j];
            sum += lj - A * std::abs(C * lj - X[i][j]);
          }
          Xn[i][j] = std::clamp(sum / 3.0, lb[j], ub[j]);
        }
      } else {                                               // WOA
        const double pr = U(rng), A = 2.0 * a * U(rng) - a, C = 2.0 * U(rng), l = 2.0 * U(rng) - 1.0;
        int rnd = static_cast<int>(U(rng) * P) % P;
        for (int j = 0; j < dim; ++j) {
          double nv;
          if (pr < 0.5) {
            const double ref = (std::abs(A) < 1.0) ? leader[j] : X[rnd][j];
            nv = ref - A * std::abs(C * ref - X[i][j]);
          } else {
            nv = std::abs(leader[j] - X[i][j]) * std::exp(p.woa_b * l) * std::cos(TWO_PI * l) + leader[j];
          }
          Xn[i][j] = std::clamp(nv, lb[j], ub[j]);
        }
      }
    }
    evalBatch(Xn, En);
    for (int i = 0; i < P; ++i) {
      En[i].cost += p.bound_penalty_weight * pen[i];
      if (standard) {
        if (!p.greedy_selection || !better(E[i], En[i])) {X[i] = Xn[i]; E[i] = En[i];}
      } else {
        X[i] = Xn[i]; E[i] = En[i];                          // PSO / GWO / WOA move unconditionally
        if (p.method == Method::kPso && better(E[i], PE[i])) {PB[i] = X[i]; PE[i] = E[i];}
      }
      if (better(E[i], leader_e)) {                          // strict: the leader only ever improves
        leader = X[i]; leader_e = E[i]; stall = -1;
      }
    }
    ++stall;
    R.history.push_back(leader_e.cost);
    if (stall >= p.stall_iterations) {++t; break;}
  }

  R.best = leader;
  R.eval = leader_e;
  R.iterations = t;
  R.elapsed_s = elapsed();
  return R;
}

}  // namespace agrobot_emra_smoother
