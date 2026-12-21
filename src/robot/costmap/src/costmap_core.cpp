#include "costmap_core.hpp"

#include <cmath>

namespace robot
{

CostmapCore::CostmapCore(const rclcpp::Logger& logger) : logger_(logger) {}

bool CostmapCore::convertToGrid(double range, double angle, int &x_grid, int &y_grid) {
    int origin_x = width_ / 2;
    int origin_y = height_ / 2;

    x_grid = static_cast<int>(std::round(range * std::cos(angle) / resolution_)) + origin_x;
    y_grid = static_cast<int>(std::round(range * std::sin(angle) / resolution_)) + origin_y;

if (x_grid >= 0 && x_grid < width_ && y_grid >= 0 && y_grid < height_) {
  return true;
}
return false;

}
}