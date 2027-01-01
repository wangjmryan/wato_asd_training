#include <chrono>
#include <cmath>

#include "map_memory_node.hpp"

MapMemoryNode::MapMemoryNode() : Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger())) {
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>("/costmap", 10, std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom/filtered", 10, std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));
  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);
  timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&MapMemoryNode::timerCallback, this));
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  if (!have_odom_) return;

  // remember where the robot was when this costmap arrived
  latest_costmap_ = *msg;
  scan_x_ = robot_x_;
  scan_y_ = robot_y_;
  scan_yaw_ = robot_yaw_;
  have_costmap_ = true;
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  robot_x_ = msg->pose.pose.position.x;
  robot_y_ = msg->pose.pose.position.y;

  const auto &q = msg->pose.pose.orientation;
  robot_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  double dx = robot_x_ - last_x_;
  double dy = robot_y_ - last_y_;
  if (!have_odom_ || std::sqrt(dx * dx + dy * dy) >= distance_threshold_) {
    should_update_ = true;
  }
  have_odom_ = true;
}

void MapMemoryNode::timerCallback() {
    if (should_update_ && have_costmap_ && have_odom_) {
    map_memory_.integrateCostmap(latest_costmap_, scan_x_, scan_y_, scan_yaw_);
    last_x_ = scan_x_;
    last_y_ = scan_y_;
    should_update_ = false;
  }

  nav_msgs::msg::OccupancyGrid msg;
  msg.header.stamp = this->get_clock()->now();
  msg.header.frame_id = "sim_world";

  msg.info.resolution = map_memory_.getResolution();
  msg.info.width = map_memory_.getWidth();
  msg.info.height = map_memory_.getHeight();
  msg.info.origin.position.x = map_memory_.getOriginX();
  msg.info.origin.position.y = map_memory_.getOriginY();
  msg.info.origin.orientation.w = 1.0;

  msg.data = map_memory_.getMap();
  map_pub_->publish(msg);
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
