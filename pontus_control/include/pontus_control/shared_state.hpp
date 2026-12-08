#ifndef PONTUS_CONTROL__SHARED_STATE_HPP_
#define PONTUS_CONTROL__SHARED_STATE_HPP_

#include <mutex>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "pontus_interfaces/msg/mission_second_perception.hpp"
#include "pontus_interfaces/msg/mission_third_perception.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pontus_control {

struct state_snapshot {
  mavros_msgs::msg::State mavros_state;
  double local_x{0.0};
  double local_y{0.0};
  bool has_pose{false};

  pontus_interfaces::msg::MissionSecondPerception m2_msg;
  rclcpp::Time m2_time{0, 0, RCL_ROS_TIME};
  bool has_m2{false};

  pontus_interfaces::msg::MissionThirdPerception m3_msg;
  rclcpp::Time m3_time{0, 0, RCL_ROS_TIME};
  bool has_m3{false};
};

class shared_state {
public:
  void update_mavros_state(const mavros_msgs::msg::State & msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    data_.mavros_state = msg;
  }

  void update_pose(const geometry_msgs::msg::PoseStamped & msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    data_.local_x = msg.pose.position.x;
    data_.local_y = msg.pose.position.y;
    data_.has_pose = true;
  }

  void update_m2(const pontus_interfaces::msg::MissionSecondPerception & msg, const rclcpp::Time & stamp) {
    std::lock_guard<std::mutex> lock(mtx_);
    data_.m2_msg = msg;
    data_.m2_time = stamp;
    data_.has_m2 = true;
  }

  void update_m3(const pontus_interfaces::msg::MissionThirdPerception & msg, const rclcpp::Time & stamp) {
    std::lock_guard<std::mutex> lock(mtx_);
    data_.m3_msg = msg;
    data_.m3_time = stamp;
    data_.has_m3 = true;
  }

  state_snapshot get_snapshot() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return data_;
  }

private:
  mutable std::mutex mtx_;
  state_snapshot data_;
};

}  // namespace pontus_control

#endif  // PONTUS_CONTROL__SHARED_STATE_HPP_