#include "map_memory_core.hpp"

#include <cmath>

namespace robot
{

MapMemoryCore::MapMemoryCore(const rclcpp::Logger& logger) : logger_(logger) {
  map_.assign(width_ * height_, -1);  // -1 = unknown
}
  

void MapMemoryCore::integrateCostmap(const nav_msgs::msg::OccupancyGrid& costmap, double robot_x, double robot_y, double robot_yaw) {
  int cw = static_cast<int>(costmap.info.width);
  int ch = static_cast<int>(costmap.info.height);
  double res = costmap.info.resolution;
  double ox = costmap.info.origin.position.x;
  double oy = costmap.info.origin.position.y;

  double cos_yaw = std::cos(robot_yaw);
  double sin_yaw = std::sin(robot_yaw);

  for (int cy = 0; cy < ch; ++cy) {
    for (int cx = 0; cx < cw; ++cx) {
      int value = costmap.data[cy * cw + cx];
      if (value < 0) continue;

      // cell position in the robot's frame (meters)
      double xr = ox + (cx + 0.5) * res;
      double yr = oy + (cy + 0.5) * res;

      // only trust free space within 3 m of the robot
      if (value == 0 && std::sqrt(xr * xr + yr * yr) > 3.0) continue;

      // rotate by the heading and add the robot's position
      double xw = robot_x + xr * cos_yaw - yr * sin_yaw;
      double yw = robot_y + xr * sin_yaw + yr * cos_yaw;

      // which map cell is (xw, yw) in?
      int mx = static_cast<int>(std::floor((xw - origin_x_) / resolution_));
      int my = static_cast<int>(std::floor((yw - origin_y_) / resolution_));
      
      // skip cells which fall off the map
      if (mx < 0 || mx >= width_ || my < 0 || my >= height_) continue;

      // keeps highest cost in cell history
      int index = my * width_ + mx;
      if (value > map_[index]) {
        map_[index] = static_cast<int8_t>(value);
      }
    }
  }
}
}