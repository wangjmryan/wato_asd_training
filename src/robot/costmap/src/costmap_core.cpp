#include "costmap_core.hpp"

#include <algorithm>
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

void CostmapCore::initializeCostmap() {
    grid_.assign(width_ * height_, -1);  // -1 = unknown
}

void CostmapCore::markFreeSpace(const std::vector<float>& ranges, double angle_min, double angle_increment, double range_max) {
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      // cell position relative to the lidar (meters)
      double dx = (x - width_ / 2) * resolution_;
      double dy = (y - height_ / 2) * resolution_;

      // which beam points at this cell?
      int beam = static_cast<int>(std::round((std::atan2(dy, dx) - angle_min) / angle_increment));
      if (beam < 0 || beam >= static_cast<int>(ranges.size())) continue;

      // free if the beam went past this cell before hitting something
      double range = std::min(static_cast<double>(ranges[beam]), range_max);
      if (std::sqrt(dx * dx + dy * dy) < range) {
        grid_[y * width_ + x] = 0;
      }
    }
  }
}

void CostmapCore::markObstacle(int x_grid, int y_grid) {
    grid_[y_grid * width_ + x_grid] = 100;
}

void CostmapCore::inflateObstacles() {
  int radius_cells = static_cast<int>(inflation_radius_ / resolution_);

  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (grid_[y * width_ + x] != 100) continue;

      for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
        for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
          int nx = x + dx;
          int ny = y + dy;

          // skip cells that are off the grid
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) continue;

          // distance from the obstacle in metres (pythagorean thm)
          double distance = std::sqrt(dx * dx + dy * dy) * resolution_;

          // skip cells beyond the inflation radius
          if (distance > inflation_radius_) continue;

          // cost fades linearly from max_cost_ at the obstacle to 0 at the radius
          int cost = static_cast<int>(max_cost_ * (1.0 - distance / inflation_radius_));

          // keep the higher cost
          int index = ny * width_ + nx;
          if (cost > 0 && cost > grid_[index]) {
            grid_[index] = static_cast<int8_t>(cost);
          }
        }
      }
    }
  }
}

}