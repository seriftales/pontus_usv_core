#ifndef PONTUS_CONTROL__MISSION_1_WAYPOINT_HPP_
#define PONTUS_CONTROL__MISSION_1_WAYPOINT_HPP_

#include <memory>
#include <string>
#include <vector>

#include "pontus_control/async_logger.hpp"
#include "pontus_control/mission_base.hpp"

namespace pontus_control {

struct waypoint_2d {
  std::string name;
  double gz_x;
  double gz_y;
};

class mission_1_waypoint : public mission_base {
public:
  mission_1_waypoint(
    double origin_x,
    double origin_y,
    const std::vector<double> & wp_x,
    const std::vector<double> & wp_y,
    double wp_radius,
    std::shared_ptr<async_logger> logger);

  void reset() override;
  control_command step(const state_snapshot & state, const rclcpp::Time & now) override;
  bool is_completed() const override;
  std::string name() const override { return "GOREV_1_WAYPOINT"; }

private:
  double origin_x_;
  double origin_y_;
  double wp_radius_;
  std::shared_ptr<async_logger> logger_;

  std::vector<waypoint_2d> waypoints_;
  size_t wp_index_{0};
  bool completed_{false};
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__MISSION_1_WAYPOINT_HPP_