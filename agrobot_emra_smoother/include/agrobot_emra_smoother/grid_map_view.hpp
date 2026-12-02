#pragma once
// ROS-free snapshot of a (region of a) costmap with a Euclidean distance transform.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace agrobot_emra_smoother
{

constexpr uint8_t kCostInscribed = 253;
constexpr uint8_t kCostLethal = 254;
constexpr uint8_t kCostUnknown = 255;

struct Vec2
{
  double x{0.0};
  double y{0.0};
};

inline double dist(const Vec2 & a, const Vec2 & b) {return std::hypot(a.x - b.x, a.y - b.y);}

class GridView
{
public:
  int w{0}, h{0};
  double res{0.05};
  double ox{0.0}, oy{0.0};          // world coords of the lower-left corner of cell (0,0)
  bool allow_unknown{false};
  std::vector<uint8_t> cost;        // w*h, row-major (y*w+x), Nav2 cost values
  std::vector<float> edt;           // metres: cell-centre distance to nearest blocked cell / border

  void init(int width, int height, double resolution, double origin_x, double origin_y, bool allow_unk);

  int idx(int x, int y) const {return y * w + x;}
  bool inside(int x, int y) const {return x >= 0 && y >= 0 && x < w && y < h;}
  bool worldToCell(double wx, double wy, int & cx, int & cy) const;
  Vec2 cellCenter(int cx, int cy) const {return {ox + (cx + 0.5) * res, oy + (cy + 0.5) * res};}

  // A cell the robot can never touch: lethal, or unknown when unknown space is not allowed.
  bool blockedCell(int x, int y) const;

  // Must be called after cost has been filled.
  void computeEdt();

  // Voronoi field (Dolgov, Thrun, Montemerlo, Diebel 2010, "Path planning for autonomous vehicles in
  // unknown semi-structured environments", IJRR 29(5)):
  //   rho = alpha/(alpha+dO) * dV/(dO+dV) * (dO-dmax)^2/dmax^2   for dO < dmax, else 0
  // dO = distance from the robot body to the nearest obstacle (EDT - body_radius, >= 0),
  // dV = distance to the generalised Voronoi diagram of the obstacle clusters.
  // rho is 1 at the safety boundary, 0 on the centre line between obstacles and 0 in open space,
  // so it centres a path in corridors / crop rows without pushing it around in the open.
  // Only blocked cells count as obstacles (not the view border). Must be called after computeEdt().
  // Fills `vfield` (0..1) and `vdist`; empty() means not computed.
  void computeVoronoiField(double body_radius, double d_max, double alpha);

  // Fast, approximate clearance (bilinear EDT minus half a cell). <0 outside / inside obstacles.
  // Used by the optimiser's objective; NEVER used as the final safety authority.
  double clearanceEst(double px, double py) const;

  // Bilinear Voronoi field, 1 outside the view, 0 if the field was not computed.
  double voronoiEst(double px, double py) const;
  std::vector<float> vfield;        // w*h, Voronoi field 0..1
  std::vector<float> vdist;         // w*h, metres to the nearest Voronoi (centre-line) cell


  // Exact distance from a point to the nearest blocked cell *square* (or the grid border),
  // capped at `cap`. Cells outside the view are treated as blocked.
  double exactClearance(double px, double py, double cap) const;
};

}  // namespace agrobot_emra_smoother
