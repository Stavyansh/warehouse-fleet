#include "wh_costmap_layer/path_cost.hpp"

#include <algorithm>
#include <cmath>

namespace wh_costmap_layer
{

void CellBounds::add(int i, int j)
{
  if (empty()) {
    min_i = max_i = i;
    min_j = max_j = j;
    return;
  }
  min_i = std::min(min_i, i);
  max_i = std::max(max_i, i);
  min_j = std::min(min_j, j);
  max_j = std::max(max_j, j);
}

void CellBounds::add(const CellBounds & o)
{
  if (o.empty()) {
    return;
  }
  add(o.min_i, o.min_j);
  add(o.max_i, o.max_j);
}

std::uint8_t pathCost(double along, double across, const PathCostParams & p)
{
  if (along < 0.0 || along > p.lookahead_m || across > p.radius_m + p.falloff_m) {
    return 0;
  }
  const double frac = p.lookahead_m > 0.0 ? along / p.lookahead_m : 0.0;
  const double c = p.peak - (static_cast<double>(p.peak) - p.tail) * frac;
  double side = 1.0;
  if (across > p.radius_m) {
    side = p.falloff_m > 0.0 ? 1.0 - (across - p.radius_m) / p.falloff_m : 0.0;
  }
  return static_cast<std::uint8_t>(std::lround(std::max(0.0, c * side)));
}

std::vector<Point> trimPath(const std::vector<Point> & path, double lookahead_m)
{
  std::vector<Point> out;
  if (path.empty()) {
    return out;
  }
  out.push_back(path.front());
  double s = 0.0;
  for (size_t k = 1; k < path.size(); ++k) {
    const double dx = path[k].x - path[k - 1].x;
    const double dy = path[k].y - path[k - 1].y;
    const double d = std::hypot(dx, dy);
    if (s + d >= lookahead_m) {
      const double t = d > 0.0 ? (lookahead_m - s) / d : 0.0;
      out.push_back({path[k - 1].x + t * dx, path[k - 1].y + t * dy});
      return out;
    }
    s += d;
    out.push_back(path[k]);
  }
  return out;
}

CellBounds stampPath(const std::vector<Point> & path, const PathCostParams & p, GridView & g)
{
  CellBounds b;
  std::vector<Point> pts = trimPath(path, p.lookahead_m);
  if (pts.empty() || g.resolution <= 0.0) {
    return b;
  }
  if (pts.size() == 1) {
    pts.push_back(pts.front());
  }
  const double reach = p.radius_m + p.falloff_m;

  // For each segment, every cell within reach of it gets the cost of its
  // closest point on the segment (distance along the path, distance across);
  // the maximum over segments is kept.
  double s0 = 0.0;
  for (size_t k = 1; k < pts.size(); ++k) {
    const Point a = pts[k - 1], e = pts[k];
    const double dx = e.x - a.x, dy = e.y - a.y;
    const double len2 = dx * dx + dy * dy;
    const double len = std::sqrt(len2);
    const int i0 = static_cast<int>(std::floor((std::min(a.x, e.x) - reach - g.origin_x) / g.resolution));
    const int i1 = static_cast<int>(std::floor((std::max(a.x, e.x) + reach - g.origin_x) / g.resolution));
    const int j0 = static_cast<int>(std::floor((std::min(a.y, e.y) - reach - g.origin_y) / g.resolution));
    const int j1 = static_cast<int>(std::floor((std::max(a.y, e.y) + reach - g.origin_y) / g.resolution));
    for (int j = std::max(0, j0); j <= std::min(g.size_y - 1, j1); ++j) {
      const double y = g.origin_y + (j + 0.5) * g.resolution;
      for (int i = std::max(0, i0); i <= std::min(g.size_x - 1, i1); ++i) {
        const double x = g.origin_x + (i + 0.5) * g.resolution;
        double t = len2 > 0.0 ? ((x - a.x) * dx + (y - a.y) * dy) / len2 : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        const double across = std::hypot(x - (a.x + t * dx), y - (a.y + t * dy));
        const std::uint8_t c = pathCost(s0 + t * len, across, p);
        if (c == 0) {
          continue;
        }
        std::uint8_t & cell = g.data[static_cast<size_t>(j) * g.size_x + i];
        if (c > cell) {
          cell = c;
        }
        b.add(i, j);
      }
    }
    s0 += len;
  }
  return b;
}

}  // namespace wh_costmap_layer
