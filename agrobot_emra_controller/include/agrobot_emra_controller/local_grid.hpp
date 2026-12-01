#pragma once
// ROS-free snapshot of the local costmap window plus two distance fields:
//   obstacle field: metres from a cell centre to the nearest lethal / unknown cell
//   path field:     metres to the nearest rasterised point of the global plan (for the tracking cost)
// Buffers are reused between cycles (no allocation when the window size does not change).
#include <cstdint>
#include <vector>

namespace agrobot_emra_controller
{

struct Vec2
{
  double x{0.0};
  double y{0.0};
};

class LocalGrid
{
public:
  int w{0}, h{0};
  double res{0.05};
  double ox{0.0}, oy{0.0};            // world coordinates of the lower-left corner of cell (0, 0)
  std::vector<uint8_t> cost;          // Nav2 costs, row-major (y * w + x)
  std::vector<float> obst;            // metres to the nearest obstacle cell centre (1000 if none)
  std::vector<float> path;            // metres to the plan (1000 if no plan)

  // Copies `data` (w*h Nav2 costs) and recomputes the obstacle field.
  void setCosts(int width, int height, double resolution, double origin_x, double origin_y, const uint8_t * data);
  // Rasterises the plan (world coordinates) and recomputes the path field.
  void setPlan(const std::vector<Vec2> & plan);

  bool worldToCell(double x, double y, int & cx, int & cy) const;
  // Bilinear distance lookups; return -1 when the point is outside the window.
  double obstacleDist(double x, double y) const {return sample(obst, x, y);}
  double pathDist(double x, double y) const {return sample(path, x, y);}
  // Gradient of the obstacle distance (unit vector pointing AWAY from the nearest obstacle); false if undefined.
  bool obstacleGrad(double x, double y, double & gx, double & gy) const;
  // Nav2 cost of the cell under the point scaled to [0, 1]; 1 outside the window.
  double cost01(double x, double y) const;

private:
  double sample(const std::vector<float> & f, double x, double y) const;
  void edt(const std::vector<uint8_t> & src, std::vector<float> & out);
  std::vector<uint8_t> mask_;
  std::vector<double> g_, col_, colo_, z_;
  std::vector<int> v_;
};

}  // namespace agrobot_emra_controller
