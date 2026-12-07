#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "pontus_interfaces/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

enum class mission_state : int32_t {
  idle = 0,
  gorev_1 = 1,
  gorev_2 = 2,
  gorev_3 = 3,
  bitis = 4
};

struct waypoint_2d {
  std::string name;
  double gz_x;
  double gz_y;
};

class pontus_control_node : public rclcpp::Node {
public:
  pontus_control_node() : Node("pontus_control") {
    // Gazebo baslangic orijini (WAM-V spawn konumu)
    this->declare_parameter("origin_x", 0.0);
    this->declare_parameter("origin_y", 0.0);
    this->declare_parameter("wp_acceptance_radius", 3.5);

    origin_x_ = this->get_parameter("origin_x").as_double();
    origin_y_ = this->get_parameter("origin_y").as_double();
    wp_radius_ = this->get_parameter("wp_acceptance_radius").as_double();

    // Gorev 1: Zig-zag koridor noktalari (Gazebo koordinatlari)
    m1_waypoints_ = {
      {"P1", -512.0, 205.0},
      {"P2", -487.0, 240.0},
      {"P3", -462.0, 205.0},
      {"P4", -437.0, 240.0}
    };

    // Abonelikler (MAVROS2 local_position icin Best Effort QoS sart)
    sub_state_ = this->create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", 10,
      std::bind(&pontus_control_node::state_callback, this, std::placeholders::_1));

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/mavros/local_position/pose", rclcpp::SensorDataQoS(),
      std::bind(&pontus_control_node::pose_callback, this, std::placeholders::_1));

    // Yayincilar
    pub_setpoint_pos_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/mavros/setpoint_position/local", 10);

    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/mavros/setpoint_velocity/cmd_vel_unstamped", 10);

    // Servis istemcileri
    cli_mavros_mode_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    cli_mavros_arm_ = this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    cli_perception_mode_ = this->create_client<pontus_interfaces::srv::SetMode>("/pontus/perception/set_mode");

    // Kontrol modu servisi
    srv_control_mode_ = this->create_service<pontus_interfaces::srv::SetMode>(
      "/pontus/control/set_mode",
      std::bind(&pontus_control_node::handle_set_mode, this, std::placeholders::_1, std::placeholders::_2));

    last_mavros_req_time_ = this->now();
    timer_ = this->create_wall_timer(100ms, std::bind(&pontus_control_node::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "pontus_control dugumu baslatildi (durum: IDLE).");
  }

private:
  void state_callback(const mavros_msgs::msg::State::SharedPtr msg) {
    current_mavros_state_ = *msg;
  }

  void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    current_local_x_ = msg->pose.position.x;
    current_local_y_ = msg->pose.position.y;
    has_pose_ = true;
  }

  void handle_set_mode(
    const std::shared_ptr<pontus_interfaces::srv::SetMode::Request> request,
    std::shared_ptr<pontus_interfaces::srv::SetMode::Response> response)
  {
    if (request->mode < 0 || request->mode > 4) {
      response->success = false;
      response->message = "Gecersiz mod. Gecerli degerler: 0 (IDLE), 1 (GOREV_1), 2 (GOREV_2), 3 (GOREV_3), 4 (BITIS)";
      return;
    }

    current_mission_ = static_cast<mission_state>(request->mode);
    if (current_mission_ == mission_state::gorev_1) {
      wp_index_ = 0;
    }

    notify_perception_mode(request->mode);
    response->success = true;
    response->message = "Kontrol modu guncellendi: " + std::to_string(request->mode);
    RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
  }

  void notify_perception_mode(int32_t mode) {
    if (!cli_perception_mode_->service_is_ready()) {
      return;
    }
    auto req = std::make_shared<pontus_interfaces::srv::SetMode::Request>();
    req->mode = (mode == 2 || mode == 3) ? mode : 0;
    cli_perception_mode_->async_send_request(req);
  }

  bool ensure_guided_and_armed() {
    if (!current_mavros_state_.connected) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "MAVROS baglantisi bekleniyor...");
      return false;
    }

    auto now = this->now();
    if ((now - last_mavros_req_time_).seconds() < 2.0) {
      return (current_mavros_state_.mode == "GUIDED" && current_mavros_state_.armed);
    }

    if (current_mavros_state_.mode != "GUIDED") {
      if (cli_mavros_mode_->service_is_ready()) {
        auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
        req->custom_mode = "GUIDED";
        cli_mavros_mode_->async_send_request(req);
        last_mavros_req_time_ = now;
        RCLCPP_INFO(this->get_logger(), "GUIDED moda gecis istendi...");
      }
      return false;
    }

    if (!current_mavros_state_.armed) {
      if (cli_mavros_arm_->service_is_ready()) {
        auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
        req->value = true;
        cli_mavros_arm_->async_send_request(req);
        last_mavros_req_time_ = now;
        RCLCPP_INFO(this->get_logger(), "ARM istegi gonderildi...");
      }
      return false;
    }

    return true;
  }

  void publish_stop() {
    geometry_msgs::msg::Twist stop_msg;
    stop_msg.linear.x = 0.0;
    stop_msg.angular.z = 0.0;
    pub_cmd_vel_->publish(stop_msg);
  }

  void run_mission_1() {
    if (!has_pose_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Local position verisi bekleniyor...");
      return;
    }

    if (wp_index_ >= m1_waypoints_.size()) {
      RCLCPP_INFO(this->get_logger(), "Gorev 1 (P1-P4) tamamlandi! Gorev 2'ye geciliyor...");
      publish_stop();
      current_mission_ = mission_state::gorev_2;
      notify_perception_mode(2);
      return;
    }

    const auto & wp = m1_waypoints_[wp_index_];
    double target_x = wp.gz_x - origin_x_;
    double target_y = wp.gz_y - origin_y_;

    double dx = target_x - current_local_x_;
    double dy = target_y - current_local_y_;
    double dist = std::hypot(dx, dy);

    if (dist <= wp_radius_) {
      RCLCPP_INFO(this->get_logger(), "%s noktasina ulasildi (kalan: %.2f m).", wp.name.c_str(), dist);
      wp_index_++;
      return;
    }

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = this->now();
    pose_msg.header.frame_id = "map";
    pose_msg.pose.position.x = target_x;
    pose_msg.pose.position.y = target_y;
    pose_msg.pose.position.z = 0.0;
    pub_setpoint_pos_->publish(pose_msg);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "[GOREV 1] Hedef: %s | Kalan mesafe: %.2f m | Konum: (%.1f, %.1f)",
      wp.name.c_str(), dist, current_local_x_, current_local_y_);
  }

  void control_loop() {
    if (current_mission_ == mission_state::idle || current_mission_ == mission_state::bitis) {
      return;
    }

    if (!ensure_guided_and_armed()) {
      return;
    }

    switch (current_mission_) {
      case mission_state::gorev_1:
        run_mission_1();
        break;
      case mission_state::gorev_2:
        // Faz 4C'de turuncu koridor + sari engel kacisi eklenecek
        publish_stop();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "[GOREV 2] Beklemede (Faz 4C).");
        break;
      case mission_state::gorev_3:
        // Faz 4C'de kamikaze gorsel kilitlenme eklenecek
        publish_stop();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "[GOREV 3] Beklemede (Faz 4C).");
        break;
      default:
        break;
    }
  }

  double origin_x_;
  double origin_y_;
  double wp_radius_;

  mission_state current_mission_{mission_state::idle};
  std::vector<waypoint_2d> m1_waypoints_;
  size_t wp_index_{0};

  mavros_msgs::msg::State current_mavros_state_;
  double current_local_x_{0.0};
  double current_local_y_{0.0};
  bool has_pose_{false};

  rclcpp::Time last_mavros_req_time_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr sub_state_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_setpoint_pos_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;

  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr cli_mavros_mode_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr cli_mavros_arm_;
  rclcpp::Client<pontus_interfaces::srv::SetMode>::SharedPtr cli_perception_mode_;
  rclcpp::Service<pontus_interfaces::srv::SetMode>::SharedPtr srv_control_mode_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pontus_control_node>());
  rclcpp::shutdown();
  return 0;
}
