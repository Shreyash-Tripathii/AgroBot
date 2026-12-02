#pragma once
// Moving-obstacle tracker for the EMRA controller (no ROS): clusters a lidar scan, associates the clusters over time
// and estimates their velocity, so that the controller can keep its rollouts clear of where they WILL be.
// Static structure is never reported: long clusters (walls) are skipped and small ones must move faster than min_speed.
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

#include "agrobot_emra_controller/local_grid.hpp"

namespace agrobot_emra_controller
{

struct MovingObstacle
{
  double x{0.0}, y{0.0}, vx{0.0}, vy{0.0}, r{0.2};     // position at the time it is handed over, velocity, radius
};

struct TrackerParams
{
  double cluster_gap{0.12};     // neighbouring beam end points closer than this belong to one object
  double max_extent{0.8};       // longer clusters are structure (walls)
  int min_points{3};
  double max_range{5.0};
  double gate{0.3};             // association: max distance to the predicted position
  double window_s{0.8};         // velocity = least squares over this much history
  double min_span_s{0.3};
  double min_speed{0.12};       // slower objects are left to the costmap
  double max_speed{2.0};
  int min_hits{4};
  double max_age_s{0.4};        // forget a track that was not seen this long
  double radius_pad{0.05};
};

class DynamicTracker
{
public:
  explicit DynamicTracker(const TrackerParams & p = TrackerParams()) : p_(p) {}
  void setParams(const TrackerParams & p) {p_ = p;}
  void clear() {tracks_.clear();}

  // `pts`: end points of the valid beams in a fixed frame, in beam order (NaN x = no return); `sensor`: lidar position.
  void update(double t, const std::vector<Vec2> & pts, const Vec2 & sensor)
  {
    std::vector<Blob> blobs = cluster(pts, sensor);
    for (auto & tr : tracks_) {tr.matched = false;}
    for (const Blob & b : blobs) {
      Track * best = nullptr;
      double bd = p_.gate;
      for (auto & tr : tracks_) {
        if (tr.matched) {continue;}
        const Vec2 pr = tr.predict(t);
        const double d = std::hypot(pr.x - b.c.x, pr.y - b.c.y);
        if (d < bd) {bd = d; best = &tr;}
      }
      if (!best) {tracks_.push_back(Track()); best = &tracks_.back();}
      best->add(t, b, p_);
      best->matched = true;
    }
    tracks_.erase(
      std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & tr) {return t - tr.last_t > p_.max_age_s;}),
      tracks_.end());
    last_t_ = t;
  }

  // Confirmed moving objects, extrapolated to time `t`.
  std::vector<MovingObstacle> obstacles(double t) const
  {
    std::vector<MovingObstacle> out;
    for (const auto & tr : tracks_) {
      if (tr.hits < p_.min_hits || t - tr.last_t > p_.max_age_s) {continue;}
      const double sp = std::hypot(tr.vx, tr.vy);
      if (sp < p_.min_speed || sp > p_.max_speed) {continue;}
      const Vec2 pr = tr.predict(t);
      out.push_back({pr.x, pr.y, tr.vx, tr.vy, tr.r + p_.radius_pad});
    }
    return out;
  }

private:
  struct Blob {Vec2 c; double r;};
  struct Track
  {
    std::deque<double> t, x, y;
    double vx{0.0}, vy{0.0}, r{0.1}, last_t{-1e9};
    int hits{0};
    bool matched{false};
    Vec2 predict(double tq) const
    {
      if (t.empty()) {return {0.0, 0.0};}
      return {x.back() + vx * (tq - t.back()), y.back() + vy * (tq - t.back())};
    }
    void add(double tn, const Blob & b, const TrackerParams & p)
    {
      t.push_back(tn); x.push_back(b.c.x); y.push_back(b.c.y);
      while (!t.empty() && tn - t.front() > p.window_s) {t.pop_front(); x.pop_front(); y.pop_front();}
      r = hits ? 0.8 * r + 0.2 * b.r : b.r;
      ++hits;
      last_t = tn;
      vx = vy = 0.0;
      if (t.size() >= 3 && t.back() - t.front() >= p.min_span_s) {      // least-squares slope
        double mt = 0, mx = 0, my = 0;
        for (size_t i = 0; i < t.size(); ++i) {mt += t[i]; mx += x[i]; my += y[i];}
        mt /= t.size(); mx /= t.size(); my /= t.size();
        double stt = 0, stx = 0, sty = 0;
        for (size_t i = 0; i < t.size(); ++i) {
          stt += (t[i] - mt) * (t[i] - mt); stx += (t[i] - mt) * (x[i] - mx); sty += (t[i] - mt) * (y[i] - my);
        }
        if (stt > 1e-9) {vx = stx / stt; vy = sty / stt;}
      }
    }
  };

  std::vector<Blob> cluster(const std::vector<Vec2> & pts, const Vec2 & s) const
  {
    std::vector<Blob> out;
    std::vector<Vec2> cur;
    auto flush = [&]() {
        if (static_cast<int>(cur.size()) >= p_.min_points) {
          const double ext = std::hypot(cur.back().x - cur.front().x, cur.back().y - cur.front().y);
          if (ext <= p_.max_extent) {
            Vec2 m{0.0, 0.0};
            for (const auto & q : cur) {m.x += q.x; m.y += q.y;}
            m.x /= cur.size(); m.y /= cur.size();
            const double r = std::clamp(0.5 * ext, 0.05, 0.5 * p_.max_extent);
            // the visible arc of a round object lies in front of its centre: push the estimate away from the sensor
            const double d = std::max(1e-6, std::hypot(m.x - s.x, m.y - s.y));
            const double k = 2.0 / M_PI * r;
            out.push_back({{m.x + k * (m.x - s.x) / d, m.y + k * (m.y - s.y) / d}, r});
          }
        }
        cur.clear();
      };
    for (const auto & q : pts) {
      if (!std::isfinite(q.x) || std::hypot(q.x - s.x, q.y - s.y) > p_.max_range) {flush(); continue;}
      if (!cur.empty() && std::hypot(q.x - cur.back().x, q.y - cur.back().y) > p_.cluster_gap) {flush();}
      cur.push_back(q);
    }
    flush();
    return out;
  }

  TrackerParams p_;
  std::vector<Track> tracks_;
  double last_t_{0.0};
};

}  // namespace agrobot_emra_controller
