#ifndef MAP_MEMORY_CORE_HPP_
#define MAP_MEMORY_CORE_HPP_

#include <cstdint>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace robot
{

class MapMemoryCore {
  public:
    explicit MapMemoryCore(const rclcpp::Logger& logger);

    void integrateCostmap(const nav_msgs::msg::OccupancyGrid& costmap, double robot_x, double robot_y, double robot_yaw);

    const std::vector<int8_t>& getMap() const { return map_; }
    double getResolution() const { return resolution_; }
    int getWidth() const { return width_; }
    int getHeight() const { return height_; }
    double getOriginX() const { return origin_x_; }
    double getOriginY() const { return origin_y_; }

  private:
    rclcpp::Logger logger_;

    double resolution_ = 0.2;
    int width_ = 200;
    int height_ = 200;
    double origin_x_ = -20.0;
    double origin_y_ = -20.0;
    std::vector<int8_t> map_;
};

}  

#endif  
