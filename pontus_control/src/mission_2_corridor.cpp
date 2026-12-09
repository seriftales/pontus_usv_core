#include "pontus_control/mission_2_corridor.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace pontus_control {

mission_2_corridor::mission_2_corridor(
  const mission_2_config & cfg,
  std::shared_ptr<async_logger> logger)
: cfg_(cfg),
  logger_(std::move(logger)),
  k_orange_smooth_(cfg.k_total),
  k_yellow_smooth_(0.0)
{
}

void mission_2_corridor::reset() {
  k_orange_smooth_ = cfg_.k_total;
  k_yellow_smooth_ = 0.0;
  corridor_entered_ = false;
  lost_timer_active_ = false;
  completed_ = false;
  if (logger_) {
    logger_->log("INFO", "[GOREV 2] Sifirlandi. Koridor takibi basliyor.");
  }
}

double mission_2_corridor::smooth_transition(double current_value, double target_value) const {
  return current_value + cfg_.smooth_factor * (target_value - current_value);
}

control_command mission_2_corridor::step(const state_snapshot & state, const rclcpp::Time & now) {
  control_command cmd;
  if (completed_) {
    return cmd;
  }

  if (state.has_pose && state.local_x >= cfg_.geofence_start_x) {
    if (state.local_y >= cfg_.corridor_max_y) {
      cmd.type = command_type::velocity;
      cmd.linear_x = 0.6;
      cmd.angular_z = -0.65;
      return cmd;
    }
    if (state.local_y <= cfg_.corridor_min_y) {
      cmd.type = command_type::velocity;
      cmd.linear_x = 0.6;
      cmd.angular_z = 0.65;
      return cmd;
    }
  
  }

  bool is_fresh = state.has_m2 && ((now - state.m2_time).seconds() < 1.5);
  bool has_valid = is_fresh && state.m2_msg.has_valid_data;

  if (!has_valid) {
    if (corridor_entered_) {
      if (!lost_timer_active_) {
        lost_start_time_ = now;
        lost_timer_active_ = true;
      } else if ((now - lost_start_time_).seconds() >= cfg_.exit_timeout_sec) {
        completed_ = true;
        cmd.type = command_type::velocity;
        cmd.linear_x = 0.0;
        cmd.angular_z = 0.0;
        if (logger_) {
          logger_->log("INFO", "[GOREV 2] Koridor cikisi algilandi. Gorev 2 tamamlandi.");
        }
        return cmd;
      }
    }

    cmd.type = command_type::velocity;
    cmd.linear_x = 0.6;
    cmd.angular_z = 0.0;
    return cmd;
  }

  corridor_entered_ = true;
  lost_timer_active_ = false;

  const auto & msg = state.m2_msg;

  bool valid_left = std::isfinite(msg.left_orange_distance) && msg.left_orange_distance > 0.1;
  bool valid_right = std::isfinite(msg.right_orange_distance) && msg.right_orange_distance > 0.1;
  bool left_wall_danger = valid_left && msg.left_orange_distance < cfg_.wall_guard_dist;
  bool right_wall_danger = valid_right && msg.right_orange_distance < cfg_.wall_guard_dist;

  bool yellow_in_range = std::isfinite(msg.closest_yellow_distance) &&
                         msg.closest_yellow_distance > 0.1 &&
                         msg.closest_yellow_distance <= cfg_.threshold;

  double k_yellow_target = 0.0;
  if (yellow_in_range) {
    k_yellow_target = std::min(
      cfg_.k_total,
      (cfg_.threshold - msg.closest_yellow_distance) * cfg_.weight_factor);
  }
  double k_orange_target = cfg_.k_total - k_yellow_target;

  k_orange_smooth_ = smooth_transition(k_orange_smooth_, k_orange_target);
  k_yellow_smooth_ = smooth_transition(k_yellow_smooth_, k_yellow_target);

  double oranges_penalty = 0.0;
  if (valid_left && valid_right) {
    oranges_penalty = (msg.right_orange_distance - msg.left_orange_distance) * k_orange_smooth_;
  } else if (valid_left && !valid_right) {
    oranges_penalty = 8.0 * k_orange_smooth_;
  } else if (valid_right && !valid_left) {
    oranges_penalty = -8.0 * k_orange_smooth_;
  }

  double yellow_penalty = 0.0;
  if (yellow_in_range) {
    yellow_penalty = (msg.is_yellow_on_right ? -1.0 : 1.0) *
                     (k_yellow_smooth_ * (cfg_.threshold - msg.closest_yellow_distance));
  }

  double total_penalty = oranges_penalty + yellow_penalty;
  double angular_z = std::clamp(
    -cfg_.turn_gain * total_penalty, -cfg_.max_yaw_rate, cfg_.max_yaw_rate);

  if (left_wall_danger) {
    angular_z = std::min(angular_z, -0.45);
  } else if (right_wall_danger) {
    angular_z = std::max(angular_z, 0.45);
  }

  double linear_x = cfg_.base_speed;
  if (yellow_in_range) {
    double ratio = std::clamp((msg.closest_yellow_distance - 2.0) / (cfg_.threshold - 2.0), 0.0, 1.0);
    linear_x = cfg_.min_avoid_speed + ratio * (cfg_.base_speed - cfg_.min_avoid_speed);
  }

  cmd.type = command_type::velocity;
  cmd.linear_x = linear_x;
  cmd.angular_z = angular_z;
  return cmd;
}

bool mission_2_corridor::is_completed() const {
  return completed_;
}

}  // namespace pontus_control