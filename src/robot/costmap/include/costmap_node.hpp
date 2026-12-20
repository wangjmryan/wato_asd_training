#ifndef COSTMAP_NODE_HPP_
#define COSTMAP_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "costmap_core.hpp"

class CostmapNode : public rclcpp::Node {
  public:
    CostmapNode();

  private:
    robot::CostmapCore costmap_;
    // declaration for callback function
    void publishMessage();
    // publisher member variable
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr data_pub_;

    // timer member variable
    rclcpp::TimerBase::SharedPtr timer_;
    // the above sends intermittent messages
};

#endif 