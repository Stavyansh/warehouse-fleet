#include "wh_costmap_layer/robot_path_layer.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"

namespace wh_costmap_layer
{

void RobotPathLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("RobotPathLayer: node expired");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("robot_count", rclcpp::ParameterValue(6));
  declareParameter("plan_topic", rclcpp::ParameterValue(std::string("plan")));
  declareParameter("lookahead_m", rclcpp::ParameterValue(params_.lookahead_m));
  declareParameter("radius_m", rclcpp::ParameterValue(params_.radius_m));
  declareParameter("falloff_m", rclcpp::ParameterValue(params_.falloff_m));
  declareParameter("peak_cost", rclcpp::ParameterValue(static_cast<int>(params_.peak)));
  declareParameter("tail_cost", rclcpp::ParameterValue(static_cast<int>(params_.tail)));
  declareParameter("max_age_s", rclcpp::ParameterValue(max_age_s_));

  int robot_count = 6;
  int peak = params_.peak, tail = params_.tail;
  std::string topic;
  node->get_parameter(getFullName("enabled"), enabled_);
  node->get_parameter(getFullName("robot_count"), robot_count);
  node->get_parameter(getFullName("plan_topic"), topic);
  node->get_parameter(getFullName("lookahead_m"), params_.lookahead_m);
  node->get_parameter(getFullName("radius_m"), params_.radius_m);
  node->get_parameter(getFullName("falloff_m"), params_.falloff_m);
  node->get_parameter(getFullName("peak_cost"), peak);
  node->get_parameter(getFullName("tail_cost"), tail);
  node->get_parameter(getFullName("max_age_s"), max_age_s_);
  // Stay below Nav2's inscribed cost (253): avoid, but never wall in.
  params_.peak = static_cast<std::uint8_t>(std::clamp(peak, 0, 252));
  params_.tail = static_cast<std::uint8_t>(std::clamp(tail, 0, static_cast<int>(params_.peak)));

  global_frame_ = layered_costmap_->getGlobalFrameID();
  rolling_ = layered_costmap_->isRolling();
  default_value_ = nav2_costmap_2d::FREE_SPACE;
  matchSize();
  current_ = true;

  // Own robot namespace, e.g. "/robot3": the first part of the costmap node's
  // namespace ("/robot3/global_costmap"). Every other robot's plan is subscribed.
  const std::string full = node->get_namespace();
  const std::string own = full.substr(0, full.find('/', 1));
  for (int k = 1; k <= robot_count; ++k) {
    const std::string ns = "/robot" + std::to_string(k);
    if (ns == own) {
      continue;
    }
    subs_.push_back(node->create_subscription<nav_msgs::msg::Path>(
        ns + "/" + topic, rclcpp::QoS(1),
        [this, ns](nav_msgs::msg::Path::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          plans_[ns] = Plan{*msg, clock_->now()};
        }));
  }
  RCLCPP_INFO(
    logger_, "RobotPathLayer %s: %zu other robots, lookahead %.1f m, radius %.2f m, cost %d..%d",
    name_.c_str(), subs_.size(), params_.lookahead_m, params_.radius_m, params_.peak,
    params_.tail);
}

std::vector<Point> RobotPathLayer::toGlobalFrame(const nav_msgs::msg::Path & path)
{
  std::vector<Point> pts;
  if (path.poses.empty()) {
    return pts;
  }
  double tx = 0.0, ty = 0.0, c = 1.0, s = 0.0;
  const std::string & from = path.header.frame_id;
  if (!from.empty() && from != global_frame_) {
    try {
      const auto t = tf_->lookupTransform(global_frame_, from, tf2::TimePointZero);
      const auto & q = t.transform.rotation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      tx = t.transform.translation.x;
      ty = t.transform.translation.y;
      c = std::cos(yaw);
      s = std::sin(yaw);
    } catch (const tf2::TransformException &) {
      return pts;
    }
  }
  pts.reserve(path.poses.size());
  for (const auto & p : path.poses) {
    const double x = p.pose.position.x, y = p.pose.position.y;
    pts.push_back({tx + c * x - s * y, ty + s * x + c * y});
  }
  return pts;
}

void RobotPathLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  if (rolling_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }
  // Rebuilt from scratch every update: plans move, and old marks must go.
  resetMaps();

  std::vector<std::vector<Point>> paths;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time now = clock_->now();
    for (const auto & kv : plans_) {
      if ((now - kv.second.received).seconds() <= max_age_s_) {
        paths.push_back(toGlobalFrame(kv.second.path));
      }
    }
  }

  GridView view{static_cast<int>(size_x_), static_cast<int>(size_y_), resolution_,
    origin_x_, origin_y_, costmap_};
  CellBounds b;
  for (const auto & p : paths) {
    b.add(stampPath(p, params_, view));
  }

  // Report the cells written now and the cells cleared from last time.
  auto grow = [&](double x0, double y0, double x1, double y1) {
      *min_x = std::min(*min_x, x0);
      *min_y = std::min(*min_y, y0);
      *max_x = std::max(*max_x, x1);
      *max_y = std::max(*max_y, y1);
    };
  if (have_last_) {
    grow(last_min_x_, last_min_y_, last_max_x_, last_max_y_);
  }
  have_last_ = !b.empty();
  if (have_last_) {
    last_min_x_ = origin_x_ + b.min_i * resolution_;
    last_min_y_ = origin_y_ + b.min_j * resolution_;
    last_max_x_ = origin_x_ + (b.max_i + 1) * resolution_;
    last_max_y_ = origin_y_ + (b.max_j + 1) * resolution_;
    grow(last_min_x_, last_min_y_, last_max_x_, last_max_y_);
  }
}

void RobotPathLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  updateWithMax(master_grid, min_i, min_j, max_i, max_j);
}

void RobotPathLayer::reset()
{
  resetMaps();
  have_last_ = false;
  current_ = true;
}

}  // namespace wh_costmap_layer

PLUGINLIB_EXPORT_CLASS(wh_costmap_layer::RobotPathLayer, nav2_costmap_2d::Layer)
