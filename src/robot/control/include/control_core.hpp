#ifndef CONTROL_CORE_HPP_
#define CONTROL_CORE_HPP_

#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace robot
{

struct Point2D
{
  double x;
  double y;
};

struct Command
{
  double linear;   // v, forward speed (m/s)
  double angular;  // w, turning speed (rad/s), positive = left
};

class ControlCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    ControlCore(const rclcpp::Logger& logger);

    Command follow(const std::vector<Point2D> &path, Point2D position, double yaw) const;
  
  private:
    rclcpp::Logger logger_;
};

} 

#endif 
