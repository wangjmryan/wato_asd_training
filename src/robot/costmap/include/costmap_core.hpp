#ifndef COSTMAP_CORE_HPP_
#define COSTMAP_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include <vector>
#include <cstdint>

namespace robot
{

class CostmapCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    explicit CostmapCore(const rclcpp::Logger& logger);

    // coverts lidar reading to grid cell indices, false if off grid
    bool convertToGrid(double range, double angle, int &x_grid, int &y_grid);

    void initializeCostmap();
    // marks cells the lidar can see through as free
    void markFreeSpace(const std::vector<float>& ranges, double angle_min, double angle_increment, double range_max);
    void markObstacle(int x_grid, int y_grid);
    void inflateObstacles();

    const std::vector<int8_t>& getGrid() const { return grid_; }
    double getResolution() const { return resolution_; }
    int getWidth() const { return width_; }
    int getHeight() const { return height_; }

  private:
    rclcpp::Logger logger_;

    double resolution_ = 0.1;
    int width_ = 300;
    int height_ = 300;

    // storage for costmap
    std::vector<int8_t> grid_;

    double inflation_radius_ = 1.5;
    int max_cost_ = 100;

};

}  

#endif  