#include "pontus_control/mission_3_kamikaze.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace pontus_control {

mission_3_kamikaze::mission_3_kamikaze(
  const mission_3_config & cfg,
  std::shared_ptr<async_logger> logger)
: cfg_(cfg),
  logger_(std::move(logger))
{
}

void mission_3_kamikaze::reset() {
  aligned_ = false;
  completed_ = false;
  if (logger_) {
    logger_->log("INFO", "[GOREV 3] Sifirlandi.Kamikaze angajman basliyor.");
  }
}

control_command mission_3_kamikaze::step(const state_snapshot & state, const rclcpp::Time & now) {
  control_command cmd;
  if (completed_) {
    return cmd;
  }

  bool is_fresh = state.has_m3 && ((now - state.m3_time).seconds() < 1.5);
  if (!is_fresh || !state.m3_msg.target_detected) {
    aligned_ = false;
    cmd.type = command_type::velocity;
    cmd.linear_x = 0.0;
    cmd.angular_z = cfg_.search_yaw_rate;
    return cmd;
  }

  bool reached = std::isfinite(state.m3_msg.target_distance) &&
                 state.m3_msg.target_distance > 0.1 &&
                 state.m3_msg.target_distance <= cfg_.hit_distance;

  if (reached) {
    completed_ = true;
    cmd.type = command_type::velocity;
    cmd.linear_x = 0.0;
    cmd.angular_z = 0.0;

    if (logger_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "[GOREV 3] Hedefe (" << state.m3_msg.detected_color
          << ") ulasildi! Mesafe: " << state.m3_msg.target_distance << " m.";
      logger_->log("INFO", oss.str());
    }
    return cmd;
  }

  double err_x = state.m3_msg.target_error_x;
  double abs_err = std::abs(err_x);
  double angular_z = std::clamp(-cfg_.kp_yaw * err_x, -cfg_.max_yaw_rate, cfg_.max_yaw_rate);

  // Histerezisli hizalama kontrolu
  if (!aligned_ && abs_err <= cfg_.align_tolerance) {
    aligned_ = true;
    if (logger_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "[GOREV 3] Hedef ortalandi (err_x=" << err_x << "), hizalanma tamamlandi.";
      logger_->log("INFO", oss.str());
    }
  } else if (aligned_ && abs_err > cfg_.realign_threshold) {
    aligned_ = false;
    if (logger_) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "[GOREV 3] Hedef kaydi (err_x=" << err_x << "), tekrar durup hizalaniyor.";
      logger_->log("INFO", oss.str());
    }
  }

  cmd.type = command_type::velocity;
  cmd.linear_x = aligned_ ? cfg_.attack_speed : 0.0;
  cmd.angular_z = angular_z;
  return cmd;
}

bool mission_3_kamikaze::is_completed() const {
  return completed_;
}

}  // namespace pontus_control