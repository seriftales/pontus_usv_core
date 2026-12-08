#ifndef PONTUS_CONTROL__MISSION_BASE_HPP_
#define PONTUS_CONTROL__MISSION_BASE_HPP_

#include <string>

#include "pontus_control/shared_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pontus_control {

enum class command_type {
  none,
  position,
  velocity
};

struct control_command {
  command_type type{command_type::none};
  double target_x{0.0};
  double target_y{0.0};
  double linear_x{0.0};
  double angular_z{0.0};
};

class mission_base {
public:
  virtual ~mission_base() = default;

  virtual void reset() = 0;
  virtual control_command step(const state_snapshot & state, const rclcpp::Time & now) = 0;
  virtual bool is_completed() const = 0;
  virtual std::string name() const = 0;
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__MISSION_BASE_HPP_