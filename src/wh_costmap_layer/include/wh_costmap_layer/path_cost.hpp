// Cost along another robot's planned path, on a plain grid (no ROS).
//
// Another robot's plan says where it is about to be. Near the start of the
// plan (where it is now, or will be in a moment) the cost is highest; it falls
// linearly to `tail` at `lookahead_m` along the path, and stops there. Across
// the path the cost is flat out to `radius_m` (about half a robot width plus a
// margin) and falls linearly to zero over `falloff_m` more.
//
// Costs stay below Nav2's inscribed cost (253), so a planner avoids these
// cells when it can but may still cross them (a robot is never boxed in by
// another robot's plan).
#pragma once

#include <cstdint>
#include <vector>

namespace wh_costmap_layer
{

struct Point
{
  double x;
  double y;
};

struct PathCostParams
{
  double lookahead_m = 3.0;   // how far along the other robot's path to mark
  double radius_m = 0.45;     // full cost within this distance of the path
  double falloff_m = 0.35;    // then falls to zero over this distance
  std::uint8_t peak = 180;    // cost at the start of the path
  std::uint8_t tail = 60;     // cost at lookahead_m along the path
};

// A view onto a row-major grid of costs (cell (i, j) at data[j * size_x + i]).
// Cell (i, j) covers [origin_x + i * resolution, origin_x + (i + 1) * resolution).
struct GridView
{
  int size_x;
  int size_y;
  double resolution;
  double origin_x;
  double origin_y;
  std::uint8_t * data;
};

// Cells changed by a stamp (inclusive); empty when min_i > max_i.
struct CellBounds
{
  int min_i = 1;
  int min_j = 1;
  int max_i = 0;
  int max_j = 0;
  bool empty() const {return min_i > max_i || min_j > max_j;}
  void add(int i, int j);
  void add(const CellBounds & o);
};

// Cost of a cell at distance `along` along the path and `across` from it.
std::uint8_t pathCost(double along, double across, const PathCostParams & p);

// The first `lookahead_m` of `path` (cut inside the last segment).
std::vector<Point> trimPath(const std::vector<Point> & path, double lookahead_m);

// Writes max(existing, cost) for every cell near the first lookahead_m of
// `path`, using the cell's closest point on the path. Cells off the grid
// are skipped. Returns the cells written.
CellBounds stampPath(const std::vector<Point> & path, const PathCostParams & p, GridView & grid);

}  // namespace wh_costmap_layer
