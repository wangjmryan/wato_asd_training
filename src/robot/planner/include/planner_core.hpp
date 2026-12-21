#ifndef PLANNER_CORE_HPP_
#define PLANNER_CORE_HPP_

#include <functional>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace robot
{

// one square on the grid
struct CellIndex
{
  int x;
  int y;

  CellIndex(int xx, int yy) : x(xx), y(yy) {}
  CellIndex() : x(0), y(0) {}

  //tests if squares match
  bool operator==(const CellIndex &other) const { return x == other.x && y == other.y; }
  bool operator!=(const CellIndex &other) const { return !(*this == other); }
};

// CellIndex becomes a key in unordered_map
struct CellIndexHash
{
  std::size_t operator()(const CellIndex &idx) const
  {
    return std::hash<int>()(idx.x) ^ (std::hash<int>()(idx.y) << 1);
  }
};

// one entry in the open list
struct AStarNode
{
  CellIndex index;
  double f_score;

  AStarNode(CellIndex idx, double f) : index(idx), f_score(f) {}
};

// makes the priority queue give the lowest f first
struct CompareF
{
  bool operator()(const AStarNode &a, const AStarNode &b) const { return a.f_score > b.f_score; }
};

class PlannerCore {
  public:
    explicit PlannerCore(const rclcpp::Logger& logger);

    // returns squares from start to goal or an empty list if there isnt a path
    std::vector<CellIndex> planPath(
      const nav_msgs::msg::OccupancyGrid &map, CellIndex start, CellIndex goal) const;

  private:
    rclcpp::Logger logger_;
};

}  

#endif  
