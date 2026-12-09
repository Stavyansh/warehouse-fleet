#include <gtest/gtest.h>

#include <vector>

#include "wh_costmap_layer/path_cost.hpp"

using wh_costmap_layer::CellBounds;
using wh_costmap_layer::GridView;
using wh_costmap_layer::PathCostParams;
using wh_costmap_layer::Point;
using wh_costmap_layer::pathCost;
using wh_costmap_layer::stampPath;
using wh_costmap_layer::trimPath;

namespace
{
struct Grid
{
  std::vector<std::uint8_t> cells;
  GridView view;
  // 10 m x 4 m at 0.05 m, origin (0, 0).
  Grid()
  : cells(200 * 80, 0), view{200, 80, 0.05, 0.0, 0.0, cells.data()} {}
  std::uint8_t at(double x, double y) const
  {
    const int i = static_cast<int>(x / 0.05);
    const int j = static_cast<int>(y / 0.05);
    return cells[j * 200 + i];
  }
};
}  // namespace

TEST(PathCost, PeakAtStartTailAtLookahead)
{
  PathCostParams p;
  EXPECT_EQ(pathCost(0.0, 0.0, p), p.peak);
  EXPECT_EQ(pathCost(p.lookahead_m, 0.0, p), p.tail);
  EXPECT_EQ(pathCost(p.lookahead_m / 2, 0.0, p), (p.peak + p.tail) / 2);
}

TEST(PathCost, ZeroBeyondLookaheadAndReach)
{
  PathCostParams p;
  EXPECT_EQ(pathCost(p.lookahead_m + 0.01, 0.0, p), 0);
  EXPECT_EQ(pathCost(0.0, p.radius_m + p.falloff_m + 0.01, p), 0);
  EXPECT_EQ(pathCost(-0.1, 0.0, p), 0);
}

TEST(PathCost, FlatInsideRadiusThenFalls)
{
  PathCostParams p;
  EXPECT_EQ(pathCost(0.0, p.radius_m, p), p.peak);
  EXPECT_EQ(pathCost(0.0, p.radius_m + p.falloff_m / 2, p), p.peak / 2);
}

TEST(PathCost, NeverReachesInscribedCost)
{
  PathCostParams p;
  for (double a = 0.0; a <= p.lookahead_m; a += 0.1) {
    for (double c = 0.0; c <= 1.0; c += 0.05) {
      EXPECT_LT(pathCost(a, c, p), 253);
    }
  }
}

TEST(TrimPath, CutsInsideTheLastSegment)
{
  const std::vector<Point> path{{0, 0}, {2, 0}, {2, 2}};
  const auto t = trimPath(path, 3.0);
  ASSERT_EQ(t.size(), 3u);
  EXPECT_DOUBLE_EQ(t[2].x, 2.0);
  EXPECT_DOUBLE_EQ(t[2].y, 1.0);
}

TEST(TrimPath, ShortPathKeptWhole)
{
  const std::vector<Point> path{{0, 0}, {1, 0}};
  EXPECT_EQ(trimPath(path, 3.0).size(), 2u);
  EXPECT_TRUE(trimPath({}, 3.0).empty());
}

TEST(StampPath, MarksAlongPathOnly)
{
  Grid g;
  PathCostParams p;
  const auto b = stampPath({{1.0, 2.0}, {9.0, 2.0}}, p, g.view);
  EXPECT_FALSE(b.empty());
  EXPECT_GE(g.at(1.02, 2.02), p.peak - 3);          // start
  EXPECT_NEAR(g.at(2.52, 2.02), (p.peak + p.tail) / 2, 4);  // half way
  EXPECT_EQ(g.at(5.0, 2.0), 0);                     // past the lookahead
  EXPECT_EQ(g.at(2.0, 3.0), 0);                     // 1 m to the side
  EXPECT_GT(g.at(2.0, 2.6), 0);                     // in the falloff
}

TEST(StampPath, KeepsHigherExistingCost)
{
  Grid g;
  g.cells[40 * 200 + 20] = 250;   // (1.0, 2.0)
  PathCostParams p;
  stampPath({{1.0, 2.0}, {3.0, 2.0}}, p, g.view);
  EXPECT_EQ(g.cells[40 * 200 + 20], 250);
}

TEST(StampPath, ClipsAtGridEdge)
{
  Grid g;
  PathCostParams p;
  const CellBounds b = stampPath({{-1.0, 0.1}, {1.0, 0.1}}, p, g.view);
  EXPECT_GE(b.min_i, 0);
  EXPECT_GE(b.min_j, 0);
  EXPECT_GT(g.at(0.02, 0.12), 0);
}

TEST(StampPath, BoundsCoverWrittenCells)
{
  Grid g;
  PathCostParams p;
  const CellBounds b = stampPath({{5.0, 2.0}, {5.0, 3.5}}, p, g.view);
  for (int j = 0; j < 80; ++j) {
    for (int i = 0; i < 200; ++i) {
      if (g.cells[j * 200 + i]) {
        EXPECT_TRUE(i >= b.min_i && i <= b.max_i && j >= b.min_j && j <= b.max_j);
      }
    }
  }
}
