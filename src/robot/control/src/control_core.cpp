#include "control_core.hpp"

#include <algorithm>
#include <cmath>

namespace robot
{

namespace
{
constexpr double LOOKAHEAD = 1.3;       // L, metres
constexpr double SPEED = 0.8;           // v, m/s
constexpr double MAX_TURN = 1.5;        // rad/s
constexpr double GOAL_TOLERANCE = 0.15; // metres
constexpr double TURN_IN_PLACE = 1.0;   // radians off target (about 57 degrees)

double distance(const Point2D &a, const Point2D &b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}
}

ControlCore::ControlCore(const rclcpp::Logger& logger) 
  : logger_(logger) {}

Command ControlCore::follow(
  const std::vector<Point2D> &path, Point2D position, double yaw) const
{
  // if no path or already at the end then stop
  if (path.empty() || distance(position, path.back()) < GOAL_TOLERANCE) {
    return {0.0, 0.0};
  }

  // find where we are on the path so we never aim at points behind us
  std::size_t closest = 0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (distance(position, path[i]) < distance(position, path[closest])) {
      closest = i;
    }
  }

  // find first point at least L away (or the last point)
  Point2D target = path.back();
  for (std::size_t i = closest; i < path.size(); ++i) {
    if (distance(position, path[i]) >= LOOKAHEAD) {
      target = path[i];
      break;
    }
  }

  // convert to the robot's view
  const double dx = target.x - position.x;
  const double dy = target.y - position.y;
  const double ahead = dx * std::cos(yaw) + dy * std::sin(yaw);
  const double side = -dx * std::sin(yaw) + dy * std::cos(yaw);

  // target far off to one side or behind: turn on the spot first
  if (std::abs(std::atan2(side, ahead)) > TURN_IN_PLACE) {
    return {0.0, side >= 0.0 ? MAX_TURN : -MAX_TURN};
  }

  // slow down near the goal
  const double speed = std::clamp(0.5 * distance(position, path.back()), 0.15, SPEED);

  // w = v * 2 * side / L^2
  const double curvature = 2.0 * side / (ahead * ahead + side * side);
  const double turn = std::clamp(speed * curvature, -MAX_TURN, MAX_TURN);
  return {speed, turn};
}

}  
