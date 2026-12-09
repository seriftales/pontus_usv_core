#ifndef PONTUS_CONTROL__MISSION_2_CORRIDOR_HPP_
#define PONTUS_CONTROL__MISSION_2_CORRIDOR_HPP_

#include <memory>
#include <string>

#include "pontus_control/async_logger.hpp"
#include "pontus_control/mission_base.hpp"

namespace pontus_control {

struct mission_2_config {
  double k_total{10.0};
  double base_speed{1.4};
  double min_avoid_speed{0.7};
  double turn_gain{0.015};
  double threshold{11.0};
  double wall_guard_dist{4.5};
  double corridor_min_y{239.5};
  double corridor_max_y{250.5};
  double weight_factor{1.7};
  double smooth_factor{0.25};
  double max_yaw_rate{0.85};
  double exit_timeout_sec{5.0};
  double geofence_start_x{-422.0};
};

class mission_2_corridor : public mission_base {
public:
  mission_2_corridor(
    const mission_2_config & cfg,
    std::shared_ptr<async_logger> logger);

  void reset() override;
  control_command step(const state_snapshot & state, const rclcpp::Time & now) override;
  bool is_completed() const override;
  std::string name() const override { return "GOREV_2_CORRIDOR"; }

private:
  double smooth_transition(double current_value, double target_value) const;

  mission_2_config cfg_;
  std::shared_ptr<async_logger> logger_;

  double k_orange_smooth_{10.0};
  double k_yellow_smooth_{0.0};

  bool corridor_entered_{false};
  bool lost_timer_active_{false};
  rclcpp::Time lost_start_time_{0, 0, RCL_ROS_TIME};
  bool completed_{false};
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__MISSION_2_CORRIDOR_HPP_