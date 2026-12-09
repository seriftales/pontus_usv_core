#include "pontus_control/mission_1_waypoint.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace pontus_control {

mission_1_waypoint::mission_1_waypoint(
  double origin_x,
  double origin_y,
  const std::vector<double> & wp_x,
  const std::vector<double> & wp_y,
  double wp_radius,
  std::shared_ptr<async_logger> logger)
: origin_x_(origin_x),
  origin_y_(origin_y),
  wp_radius_(wp_radius),
  logger_(std::move(logger))
{
size_t count = std::min(wp_x.size(), wp_y.size());
  for (size_t i = 0; i < count; ++i) {
    waypoints_.push_back({"P" + std::to_string(i + 1), wp_x[i], wp_y[i]});
  }
}

void mission_1_waypoint::reset() {
  wp_index_ = 0;
  completed_ = false;
  if (logger_) {
    logger_->log("INFO", "[GOREV 1] Sifirlandi. Hedef: P1.");
  }
}

control_command mission_1_waypoint::step(const state_snapshot & state, const rclcpp::Time & /*now*/) {
  control_command cmd;

  if (completed_ || !state.has_pose) {
    return cmd;
  }

  if (wp_index_ >= waypoints_.size()) {
    completed_ = true;
    return cmd;
  }

  const auto & wp = waypoints_[wp_index_];
  double target_x = wp.gz_x - origin_x_;
  double target_y = wp.gz_y - origin_y_;

  double dist = std::hypot(target_x - state.local_x, target_y - state.local_y);

  if (dist <= wp_radius_) {
    if (logger_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "[GOREV 1] " << wp.name << " noktasina ulasildi (kalan: " << dist << " m).";
      logger_->log("INFO", oss.str());
    }

    wp_index_++;
    if (wp_index_ >= waypoints_.size()) {
      completed_ = true;
      if (logger_) {
        logger_->log("INFO", "[GOREV 1] Tum waypointler tamamlandi.");
      }
      return cmd;
    }
  }

  const auto & active_wp = waypoints_[wp_index_];
  cmd.type = command_type::position;
  cmd.target_x = active_wp.gz_x - origin_x_;
  cmd.target_y = active_wp.gz_y - origin_y_;
  return cmd;
}

bool mission_1_waypoint::is_completed() const {
  return completed_;
}

}  // namespace pontus_control