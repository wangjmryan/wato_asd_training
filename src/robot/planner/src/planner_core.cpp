#include "planner_core.hpp"

#include <algorithm>
#include <cmath>

namespace robot
{

namespace
{
// squares with this cost or higher count as walls
constexpr int WALL_COST = 40;
// how strongly the path avoids squares that are near walls
constexpr double COST_WEIGHT = 3.0;

// h: straight-line distance to the goal, in squares
double heuristic(const CellIndex &a, const CellIndex &b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}
}

PlannerCore::PlannerCore(const rclcpp::Logger& logger) 
: logger_(logger) {}

std::vector<CellIndex> PlannerCore::planPath(
  const nav_msgs::msg::OccupancyGrid &map, CellIndex start, CellIndex goal) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);

  auto inside = [&](const CellIndex &c) {
    return c.x >= 0 && c.y >= 0 && c.x < width && c.y < height;
  };
  // the map is one long list, row after row (laid end to end)
  auto cost = [&](const CellIndex &c) {
    return static_cast<int>(map.data[c.y * width + c.x]);
  };

  if (!inside(start) || !inside(goal)) {
    return {};
  }

  // the four notebooks, which check the conditions of A* search
  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open;
  std::unordered_set<CellIndex, CellIndexHash> closed;
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> parent;

  g_score[start] = 0.0;
  open.emplace(start, heuristic(start, goal));

  while (!open.empty()) {
    const CellIndex current = open.top().index;
    open.pop();

    // a square can be in the queue twice; only use it the first time
    if (closed.count(current)) {
      continue;
    }

    if (current == goal) {
      // follow the parents back to the start, then flip the list
      std::vector<CellIndex> path{goal};
      while (path.back() != start) {
        path.push_back(parent.at(path.back()));
      }
      std::reverse(path.begin(), path.end());
      return path;
    }

    closed.insert(current);

    // all 8 neighbours, including diagonals
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const CellIndex next(current.x + dx, current.y + dy);
        if (!inside(next) || closed.count(next)) {
          continue;
        }

        // unknown squares are -1; treat them as free
        const int value = std::max(cost(next), 0);
        // skip walls, unless we started inside one and this step doesn't go deeper
        if (value >= WALL_COST && !(cost(current) >= WALL_COST && value <= cost(current))) {
          continue;
        }

        const double step = std::hypot(dx, dy);  // 1 straight, 1.41 diagonal
        const double new_g = g_score[current] + step + COST_WEIGHT * value / 100.0;

        if (!g_score.count(next) || new_g < g_score[next]) {
          g_score[next] = new_g; // remembers the distance
          parent[next] = current; // leaves a bread crumb
          open.emplace(next, new_g + heuristic(next, goal));
        }
      }
    }
  }

  return {};  // open list ran out: no path
}

} 
