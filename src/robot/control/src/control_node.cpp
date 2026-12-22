#include <chrono>
#include <cmath>
#include <memory>

#include "control_node.hpp"

ControlNode::ControlNode(): Node("control"), control_(robot::ControlCore(this->get_logger()))
{
  using std::placeholders::_1;

  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    "/path", 10, std::bind(&ControlNode::pathCallback, this, _1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&ControlNode::odomCallback, this, _1));

  cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  // 10 times a second
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&ControlNode::controlLoop, this));
}

void ControlNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  path_.clear();
  for (const auto &pose : msg->poses) {
    path_.push_back({pose.pose.position.x, pose.pose.position.y});
  }
}

void ControlNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  position_ = {msg->pose.pose.position.x, msg->pose.pose.position.y};

  // ROS stores rotation as a quaternion; pull out the heading (yaw)
  const auto &q = msg->pose.pose.orientation;
  yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  have_odom_ = true;
}

void ControlNode::controlLoop()
{
  if (!have_odom_) {
    return;
  }

  const robot::Command command = control_.follow(path_, position_, yaw_);
  const bool wants_to_move = command.linear != 0.0 || command.angular != 0.0;

  // When idle, stay quiet so Teleop still works. Send one stop message first.
  if (!wants_to_move && !moving_) {
    return;
  }

  geometry_msgs::msg::Twist twist;
  twist.linear.x = command.linear;
  twist.angular.z = command.angular;
  cmd_pub_->publish(twist);
  moving_ = wants_to_move;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}
