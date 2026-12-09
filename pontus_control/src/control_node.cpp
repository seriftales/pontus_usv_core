#include "pontus_control/control_node.hpp"

#include <chrono>
#include <string>
#include <sstream>
#include <iomanip>

#include "pontus_control/mission_1_waypoint.hpp"
#include "pontus_control/mission_2_corridor.hpp"
#include "pontus_control/mission_3_kamikaze.hpp"

using namespace std::chrono_literals;

namespace pontus_control {

control_node::control_node() : Node("pontus_control") {
  this->declare_parameter("origin_x", 0.0);
  this->declare_parameter("origin_y", 0.0);
  this->declare_parameter("wp_acceptance_radius", 3.5);
  this->declare_parameter("log_dir", "logs");
  mavros_timeout_sec_ = this->declare_parameter("watchdog_mavros_timeout_sec", 5.0);
  perception_timeout_sec_ = this->declare_parameter("watchdog_perception_timeout_sec", 4.0);
  last_connected_time_ = this->now();

  double origin_x = this->get_parameter("origin_x").as_double();
  double origin_y = this->get_parameter("origin_y").as_double();
  double wp_radius = this->get_parameter("wp_acceptance_radius").as_double();
  std::string log_dir = this->get_parameter("log_dir").as_string();

  logger_ = std::make_shared<async_logger>(log_dir);
  logger_->log("INFO", "pontus_control baslatildi. Log dosyasi: " + logger_->file_path());
  auto m1_wp_x = this->declare_parameter<std::vector<double>>(
    "m1_waypoints_x", {-512.0, -487.0, -462.0, -437.0, -428.0});
  auto m1_wp_y = this->declare_parameter<std::vector<double>>(
    "m1_waypoints_y", {205.0, 240.0, 205.0, 240.0, 245.0});

  missions_[static_cast<int32_t>(mission_mode::gorev_1)] =
    std::make_unique<mission_1_waypoint>(origin_x, origin_y, m1_wp_x, m1_wp_y, wp_radius, logger_);

  mission_2_config m2_cfg;
  m2_cfg.k_total = this->declare_parameter("m2_k_total", 10.0);
  m2_cfg.base_speed = this->declare_parameter("m2_base_speed", 1.4);
  m2_cfg.min_avoid_speed = this->declare_parameter("m2_min_avoid_speed", 0.7);
  m2_cfg.turn_gain = this->declare_parameter("m2_turn_gain", 0.015);
  m2_cfg.threshold = this->declare_parameter("m2_threshold", 11.0);
  m2_cfg.wall_guard_dist = this->declare_parameter("m2_wall_guard_dist", 4.5);
  m2_cfg.geofence_start_x = this->declare_parameter("m2_geofence_start_x", -422.0);
  m2_cfg.corridor_min_y = this->declare_parameter("m2_corridor_min_y", 237.5);
  m2_cfg.corridor_max_y = this->declare_parameter("m2_corridor_max_y", 252.5);
  m2_cfg.weight_factor = this->declare_parameter("m2_weight_factor", 1.7);
  m2_cfg.smooth_factor = this->declare_parameter("m2_smooth_factor", 0.25);
  m2_cfg.max_yaw_rate = this->declare_parameter("m2_max_yaw_rate", 0.85);
  m2_cfg.exit_timeout_sec = this->declare_parameter("m2_exit_timeout_sec", 5.0);
  

  mission_3_config m3_cfg;
  m3_cfg.attack_speed = this->declare_parameter("m3_attack_speed", 2.5);
  m3_cfg.search_yaw_rate = this->declare_parameter("m3_search_yaw_rate", 0.35);
  m3_cfg.kp_yaw = this->declare_parameter("m3_kp_yaw", 0.8);
  m3_cfg.max_yaw_rate = this->declare_parameter("m3_max_yaw_rate", 0.8);
  m3_cfg.hit_distance = this->declare_parameter("m3_hit_distance", 2.0);
  m3_cfg.align_tolerance = this->declare_parameter("m3_align_tolerance", 0.08);
  m3_cfg.realign_threshold = this->declare_parameter("m3_realign_threshold", 0.25);

  missions_[static_cast<int32_t>(mission_mode::gorev_2)] =
    std::make_unique<mission_2_corridor>(m2_cfg, logger_);
  missions_[static_cast<int32_t>(mission_mode::gorev_3)] =
    std::make_unique<mission_3_kamikaze>(m3_cfg, logger_);

  sensor_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  control_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sensor_opts;
  sensor_opts.callback_group = sensor_cb_group_;

  sub_state_ = this->create_subscription<mavros_msgs::msg::State>(
    "/mavros/state", 10,
    std::bind(&control_node::state_callback, this, std::placeholders::_1),
    sensor_opts);

  sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/mavros/local_position/pose", rclcpp::SensorDataQoS(),
    std::bind(&control_node::pose_callback, this, std::placeholders::_1),
    sensor_opts);

  sub_m2_ = this->create_subscription<pontus_interfaces::msg::MissionSecondPerception>(
    "/pontus/perception/mission2", 10,
    std::bind(&control_node::m2_callback, this, std::placeholders::_1),
    sensor_opts);

  sub_m3_ = this->create_subscription<pontus_interfaces::msg::MissionThirdPerception>(
    "/pontus/perception/mission3", 10,
    std::bind(&control_node::m3_callback, this, std::placeholders::_1),
    sensor_opts);

  pub_setpoint_pos_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/mavros/setpoint_position/local", 10);

  pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>(
    "/mavros/setpoint_velocity/cmd_vel_unstamped", 10);

  cli_mavros_mode_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
  cli_mavros_arm_ = this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
  cli_perception_mode_ = this->create_client<pontus_interfaces::srv::SetMode>("/pontus/perception/set_mode");

  srv_control_mode_ = this->create_service<pontus_interfaces::srv::SetMode>(
    "/pontus/control/set_mode",
    std::bind(&control_node::handle_set_mode, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(),
    sensor_cb_group_);

  last_mavros_req_time_ = this->now();
  timer_ = this->create_wall_timer(
    100ms,
    std::bind(&control_node::control_loop, this),
    control_cb_group_);

  RCLCPP_INFO(this->get_logger(), "pontus_control hazir (IDLE). Log: %s", logger_->file_path().c_str());
}

void control_node::state_callback(const mavros_msgs::msg::State::SharedPtr msg) {
  state_.update_mavros_state(*msg);
}

void control_node::pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  state_.update_pose(*msg);
}

void control_node::m2_callback(const pontus_interfaces::msg::MissionSecondPerception::SharedPtr msg) {
  state_.update_m2(*msg, this->now());
}

void control_node::m3_callback(const pontus_interfaces::msg::MissionThirdPerception::SharedPtr msg) {
  state_.update_m3(*msg, this->now());
}

void control_node::handle_set_mode(
  const std::shared_ptr<pontus_interfaces::srv::SetMode::Request> request,
  std::shared_ptr<pontus_interfaces::srv::SetMode::Response> response)
{
  if (request->mode < 0 || request->mode > 4) {
    response->success = false;
    response->message = "Gecersiz mod. Degerler: 0 (IDLE), 1, 2, 3, 4 (BITIS)";
    return;
  }

  {
    std::lock_guard<std::mutex> lock(mission_mtx_);
    current_mode_ = static_cast<mission_mode>(request->mode);

    auto it = missions_.find(request->mode);
    if (it != missions_.end()) {
      it->second->reset();
      mission_start_time_ = this->now();
      mission_timer_active_ = true;
      if (current_mode_ == mission_mode::gorev_1 || !run_timer_active_) {
        run_start_time_ = mission_start_time_;
        run_timer_active_ = true;
      }
    } else if (current_mode_ == mission_mode::idle || current_mode_ == mission_mode::bitis) {
      publish_stop();
    }
  }

  notify_perception_mode(request->mode);
  response->success = true;
  response->message = "Mod degistirildi: " + std::to_string(request->mode);
  logger_->log("INFO", response->message);
  RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
}

void control_node::notify_perception_mode(int32_t mode) {
  if (!cli_perception_mode_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<pontus_interfaces::srv::SetMode::Request>();
  req->mode = (mode == 2 || mode == 3 || mode == 4) ? mode : 0;
  cli_perception_mode_->async_send_request(req);
}

bool control_node::ensure_guided_and_armed(const state_snapshot & snap) {
  if (!snap.mavros_state.connected) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "MAVROS baglantisi bekleniyor...");
    return false;
  }

  auto now = this->now();
  if ((now - last_mavros_req_time_).seconds() < 2.0) {
    return (snap.mavros_state.mode == "GUIDED" && snap.mavros_state.armed);
  }

  if (snap.mavros_state.mode != "GUIDED") {
    if (cli_mavros_mode_->service_is_ready()) {
      auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
      req->custom_mode = "GUIDED";
      cli_mavros_mode_->async_send_request(req);
      last_mavros_req_time_ = now;
      logger_->log("INFO", "GUIDED moda gecis istendi.");
    }
    return false;
  }

  if (!snap.mavros_state.armed) {
    if (cli_mavros_arm_->service_is_ready()) {
      auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
      req->value = true;
      cli_mavros_arm_->async_send_request(req);
      last_mavros_req_time_ = now;
      logger_->log("INFO", "ARM istegi gonderildi.");
    }
    return false;
  }

  return true;
}

void control_node::execute_command(const control_command & cmd) {
  if (cmd.type == command_type::position) {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = this->now();
    pose_msg.header.frame_id = "map";
    pose_msg.pose.position.x = cmd.target_x;
    pose_msg.pose.position.y = cmd.target_y;
    pose_msg.pose.position.z = 0.0;
    pub_setpoint_pos_->publish(pose_msg);
  } else if (cmd.type == command_type::velocity) {
    geometry_msgs::msg::Twist twist_msg;
    twist_msg.linear.x = cmd.linear_x;
    twist_msg.angular.z = cmd.angular_z;
    pub_cmd_vel_->publish(twist_msg);
  }
}

void control_node::publish_stop() {
  geometry_msgs::msg::Twist stop_msg;
  pub_cmd_vel_->publish(stop_msg);
}

void control_node::advance_mission_locked() {
  auto now = this->now();

  if (mission_timer_active_) {
    double elapsed = (now - mission_start_time_).seconds();
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Mod " << static_cast<int32_t>(current_mode_)
        << " tamamlanma suresi: " << elapsed << " sn.";
    logger_->log("INFO", oss.str());
    RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
  }

  int32_t next_mode = static_cast<int32_t>(current_mode_) + 1;

  if (missions_.count(next_mode) > 0) {
    current_mode_ = static_cast<mission_mode>(next_mode);
    missions_[next_mode]->reset();
    mission_start_time_ = now;
    mission_timer_active_ = true;
    notify_perception_mode(next_mode);
    logger_->log("INFO", "Otomatik gecis -> Mod " + std::to_string(next_mode));
    RCLCPP_INFO(this->get_logger(), "Otomatik gecis -> Mod %d", next_mode);
  } else {
    if (run_timer_active_) {
      double total_elapsed = (now - run_start_time_).seconds();
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "TOPLAM PARKUR SURESI: " << total_elapsed << " sn.";
      logger_->log("INFO", oss.str());
      RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
      run_timer_active_ = false;
    }
    mission_timer_active_ = false;
    current_mode_ = mission_mode::bitis;
    publish_stop();
    notify_perception_mode(4);
    logger_->log("INFO", "Tanimli gorevler tamamlandi. Durum -> BITIS.");
    RCLCPP_INFO(this->get_logger(), "Tanimli gorevler tamamlandi. Durum -> BITIS.");
    std::this_thread::sleep_for(500ms);
    rclcpp::shutdown();
  }
}

void control_node::control_loop() {
  auto snap = state_.get_snapshot();

  std::lock_guard<std::mutex> lock(mission_mtx_);
  if (current_mode_ == mission_mode::idle || current_mode_ == mission_mode::bitis) {
    return;
  }
  auto now = this->now();
  if (failsafe_check_locked(snap, now)) {
    return;
  }

  if (!ensure_guided_and_armed(snap)) {
    return;
  }

  auto it = missions_.find(static_cast<int32_t>(current_mode_));
  if (it == missions_.end()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 3000,
      "Mod %d icin kayitli gorev sinifi yok!", static_cast<int32_t>(current_mode_));
    return;
  }

  auto & active_mission = it->second;
  control_command cmd = active_mission->step(snap, this->now());
  execute_command(cmd);

  if (active_mission->is_completed()) {
    advance_mission_locked();
  }
}

bool control_node::failsafe_check_locked(const state_snapshot & snap, const rclcpp::Time & now) {
  if (snap.mavros_state.connected) {
    last_connected_time_ = now;
  } else if ((now - last_connected_time_).seconds() >= mavros_timeout_sec_) {
    publish_stop();
    current_mode_ = mission_mode::idle;
    notify_perception_mode(0);
    logger_->log("ERROR", "[FAILSAFE] MAVROS baglantisi koptu! Sistem IDLE moduna alindi.");
    RCLCPP_ERROR(this->get_logger(), "[FAILSAFE] MAVROS baglantisi koptu! Sistem IDLE moduna alindi.");
    return true;
  }

  // Algilama dugumu cokme kontrolu (Mod 2/3 basladiktan en az 3 sn sonra devreye girer)
  if (mission_timer_active_ && (now - mission_start_time_).seconds() > 3.0) {
    if (current_mode_ == mission_mode::gorev_2 &&
        (!snap.has_m2 || (now - snap.m2_time).seconds() >= perception_timeout_sec_))
    {
      publish_stop();
      current_mode_ = mission_mode::idle;
      logger_->log("ERROR", "[FAILSAFE] Gorev 2 algilama akisi kesildi! Tekne durduruldu.");
      RCLCPP_ERROR(this->get_logger(), "[FAILSAFE] Gorev 2 algilama akisi kesildi! Tekne durduruldu.");
      return true;
    }
    if (current_mode_ == mission_mode::gorev_3 &&
        (!snap.has_m3 || (now - snap.m3_time).seconds() >= perception_timeout_sec_))
    {
      publish_stop();
      current_mode_ = mission_mode::idle;
      logger_->log("ERROR", "[FAILSAFE] Gorev 3 algilama akisi kesildi! Tekne durduruldu.");
      RCLCPP_ERROR(this->get_logger(), "[FAILSAFE] Gorev 3 algilama akisi kesildi! Tekne durduruldu.");
      return true;
    }
  }

  return false;

}

}  // namespace pontus_control