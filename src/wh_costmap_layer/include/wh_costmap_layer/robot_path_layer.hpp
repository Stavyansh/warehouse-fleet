// Nav2 costmap layer: cost along the next few metres of the other robots'
// planned paths (see path_cost.hpp). Thin ROS wrapper: it listens to each
// other robot's `/robot<k>/plan`, and on every costmap update re-stamps the
// recent plans into its own grid, which is merged into the master costmap
// with max().
#pragma once

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "wh_costmap_layer/path_cost.hpp"

namespace wh_costmap_layer
{

class RobotPathLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  RobotPathLayer() = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override {return false;}

private:
  struct Plan
  {
    nav_msgs::msg::Path path;
    rclcpp::Time received;
  };

  // The plan's points in this costmap's frame; empty if no transform.
  std::vector<Point> toGlobalFrame(const nav_msgs::msg::Path & path);

  PathCostParams params_;
  double max_age_s_ = 2.0;
  std::string global_frame_;
  bool rolling_ = false;

  std::mutex mutex_;
  std::map<std::string, Plan> plans_;   // by robot namespace
  std::vector<rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr> subs_;

  bool have_last_ = false;              // world bounds written last update
  double last_min_x_ = 0, last_min_y_ = 0, last_max_x_ = 0, last_max_y_ = 0;
};

}  // namespace wh_costmap_layer
