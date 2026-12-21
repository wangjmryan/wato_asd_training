#include <chrono>
#include <memory>
 
#include "costmap_node.hpp"
 
CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger())) {
  // Initialize the constructs and their parameters
  string_pub_ = this->create_publisher<std_msgs::msg::String>("/test_topic", 10);
  timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&CostmapNode::publishMessage, this));
  laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/lidar", 10, std::bind(&CostmapNode::laserCallback, this, std::placeholders::_1));
  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);
}
 
// Define the timer to publish a message every 500ms
void CostmapNode::publishMessage() {
  auto message = std_msgs::msg::String();
  message.data = "Hello, ROS 2!";
  RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
  string_pub_->publish(message);
}

void CostmapNode::laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
  costmap_.initializeCostmap();

  int marked = 0;
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    double angle = scan->angle_min + i * scan->angle_increment;
    double range = scan->ranges[i];

    if (range < scan->range_max && range > scan->range_min) {
      int x_grid, y_grid;
      if (costmap_.convertToGrid(range, angle, x_grid, y_grid)) {
        costmap_.markObstacle(x_grid, y_grid);
        ++marked;
      }
    }
  }

  costmap_.inflateObstacles();

  nav_msgs::msg::OccupancyGrid msg;
  msg.header.stamp = scan->header.stamp;
  msg.header.frame_id = scan->header.frame_id;

  msg.info.resolution = costmap_.getResolution();
  msg.info.width = costmap_.getWidth();
  msg.info.height = costmap_.getHeight();

  msg.info.origin.position.x = -costmap_.getWidth() * costmap_.getResolution() / 2.0;
  msg.info.origin.position.y = -costmap_.getHeight() * costmap_.getResolution() / 2.0;
  msg.info.origin.orientation.w = 1.0;

  msg.data = costmap_.getGrid();

  costmap_pub_->publish(msg);

  RCLCPP_INFO(this->get_logger(), "marked %d obstacle cells", marked);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}