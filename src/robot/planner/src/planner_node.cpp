#include <chrono>
#include <cmath>
#include <memory>

#include "planner_node.hpp"

namespace
{
  constexpr double GOAL_TOLERANCE = 0.5;   // metres
  constexpr double GOAL_TIMEOUT = 120.0;   // seconds
}

PlannerNode::PlannerNode() : Node("planner"), planner_(robot::PlannerCore(this->get_logger()))
{
  using std::placeholders::_1;

  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&PlannerNode::mapCallback, this, _1));
  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, _1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, _1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500), std::bind(&PlannerNode::timerCallback, this));
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  map_ = *msg;
  if (state_ == State::DRIVING_TO_GOAL) {
    makePlan();  // new obstacles may block the old path
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  goal_ = msg->point;
  goal_time_ = this->now();
  state_ = State::DRIVING_TO_GOAL;
  makePlan();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_position_ = msg->pose.pose.position;
  have_odom_ = true;
}

void PlannerNode::timerCallback()
{
  if (state_ != State::DRIVING_TO_GOAL || !have_odom_) {
    return;
  }

  const double distance =
    std::hypot(goal_.x - robot_position_.x, goal_.y - robot_position_.y);

  if (distance < GOAL_TOLERANCE) {
    RCLCPP_INFO(this->get_logger(), "Goal reached");
    stopPlanning();
  } else if ((this->now() - goal_time_).seconds() > GOAL_TIMEOUT) {
    RCLCPP_WARN(this->get_logger(), "Gave up on goal (timeout)");
    stopPlanning();
  } else {
    makePlan();
  }
}

void PlannerNode::makePlan()
{
  if (map_.data.empty() || !have_odom_) {
    RCLCPP_WARN(this->get_logger(), "Waiting for a map and odometry");
    return;
  }

  const auto cells = planner_.planPath(map_, toCell(robot_position_), toCell(goal_));
  if (cells.empty()) {
    RCLCPP_WARN(this->get_logger(), "No path to the goal");
  }
  publishPath(cells);
}

void PlannerNode::stopPlanning()
{
  state_ = State::WAITING_FOR_GOAL;
  publishPath({});  // an empty path tells the controller to stop
}

// metres -> grid square
robot::CellIndex PlannerNode::toCell(const geometry_msgs::msg::Point &point) const
{
  const auto &origin = map_.info.origin.position;
  const double resolution = map_.info.resolution;
  return robot::CellIndex(
    static_cast<int>(std::floor((point.x - origin.x) / resolution)),
    static_cast<int>(std::floor((point.y - origin.y) / resolution)));
}

// grid squares -> metres
void PlannerNode::publishPath(const std::vector<robot::CellIndex> &cells)
{
  nav_msgs::msg::Path path;
  path.header.stamp = this->now();
  path.header.frame_id = map_.header.frame_id.empty() ? "sim_world" : map_.header.frame_id;

  for (const auto &cell : cells) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = map_.info.origin.position.x + (cell.x + 0.5) * map_.info.resolution;
    pose.pose.position.y = map_.info.origin.position.y + (cell.y + 0.5) * map_.info.resolution;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  path_pub_->publish(path);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
