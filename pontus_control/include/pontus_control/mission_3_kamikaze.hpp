#ifndef PONTUS_CONTROL__MISSION_3_KAMIKAZE_HPP_
#define PONTUS_CONTROL__MISSION_3_KAMIKAZE_HPP_

#include <memory>
#include <string>

#include "pontus_control/async_logger.hpp"
#include "pontus_control/mission_base.hpp"

namespace pontus_control {

struct mission_3_config {
  double attack_speed{2.5};
  double search_yaw_rate{0.35};
  double kp_yaw{0.8};
  double max_yaw_rate{0.8};
  double hit_distance{2.0};
  double align_tolerance{0.08};
  double realign_threshold{0.25};
};

class mission_3_kamikaze : public mission_base {
public:
  mission_3_kamikaze(
    const mission_3_config & cfg,
    std::shared_ptr<async_logger> logger);

  void reset() override;
  control_command step(const state_snapshot & state, const rclcpp::Time & now) override;
  bool is_completed() const override;
  std::string name() const override { return "GOREV_3_KAMIKAZE"; }

private:
  mission_3_config cfg_;
  std::shared_ptr<async_logger> logger_;
  bool aligned_{false};
  bool completed_{false};
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__MISSION_3_KAMIKAZE_HPP_