#ifndef PONTUS_CONTROL__CONTROL_NODE_HPP_
#define PONTUS_CONTROL__CONTROL_NODE_HPP_

#include <memory>
#include <mutex>
#include <unordered_map>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "pontus_control/async_logger.hpp"
#include "pontus_control/mission_base.hpp"
#include "pontus_control/shared_state.hpp"
#include "pontus_interfaces/msg/mission_second_perception.hpp"
#include "pontus_interfaces/msg/mission_third_perception.hpp"
#include "pontus_interfaces/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"

#include "pontus_control/mission_1_waypoint.hpp"
#include "pontus_control/mission_2_corridor.hpp"
#include "pontus_control/mission_3_kamikaze.hpp"

namespace pontus_control {

enum class mission_mode : int32_t {
  idle = 0,
  gorev_1 = 1,
  gorev_2 = 2,
  gorev_3 = 3,
  bitis = 4
};

class control_node : public rclcpp::Node {
public:
  control_node();
  ~control_node() override = default;

private:
  void state_callback(const mavros_msgs::msg::State::SharedPtr msg);
  void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void m2_callback(const pontus_interfaces::msg::MissionSecondPerception::SharedPtr msg);
  void m3_callback(const pontus_interfaces::msg::MissionThirdPerception::SharedPtr msg);

  void handle_set_mode(
    const std::shared_ptr<pontus_interfaces::srv::SetMode::Request> request,
    std::shared_ptr<pontus_interfaces::srv::SetMode::Response> response);

  void notify_perception_mode(int32_t mode);
  bool ensure_guided_and_armed(const state_snapshot & snap);
  void execute_command(const control_command & cmd);
  void publish_stop();
  void advance_mission_locked();
  void control_loop();
  double mavros_timeout_sec_{5.0};
  double perception_timeout_sec_{4.0};
  bool failsafe_check_locked(const state_snapshot & snap, const rclcpp::Time & now);

  std::shared_ptr<async_logger> logger_;
  shared_state state_;

  std::mutex mission_mtx_;
  mission_mode current_mode_{mission_mode::idle};
  std::unordered_map<int32_t, std::unique_ptr<mission_base>> missions_;

  rclcpp::Time last_mavros_req_time_;
  rclcpp::CallbackGroup::SharedPtr sensor_cb_group_;
  rclcpp::CallbackGroup::SharedPtr control_cb_group_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Time last_connected_time_;
  rclcpp::Time mission_start_time_;
  rclcpp::Time run_start_time_;
  bool mission_timer_active_{false};
  bool run_timer_active_{false};

  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr sub_state_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Subscription<pontus_interfaces::msg::MissionSecondPerception>::SharedPtr sub_m2_;
  rclcpp::Subscription<pontus_interfaces::msg::MissionThirdPerception>::SharedPtr sub_m3_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_setpoint_pos_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr cli_mavros_mode_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr cli_mavros_arm_;
  rclcpp::Client<pontus_interfaces::srv::SetMode>::SharedPtr cli_perception_mode_;
  rclcpp::Service<pontus_interfaces::srv::SetMode>::SharedPtr srv_control_mode_;
  
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__CONTROL_NODE_HPP_