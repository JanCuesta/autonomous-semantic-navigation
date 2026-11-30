#include <chrono>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "asn_safety/gate_core.hpp"

using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;

namespace
{
bool is_zero(const geometry_msgs::msg::TwistStamped & command, double epsilon)
{
  const auto & twist = command.twist;
  return std::abs(twist.linear.x) <= epsilon && std::abs(twist.linear.y) <= epsilon &&
         std::abs(twist.linear.z) <= epsilon && std::abs(twist.angular.x) <= epsilon &&
         std::abs(twist.angular.y) <= epsilon && std::abs(twist.angular.z) <= epsilon;
}
}  // namespace

class SafetyGate : public rclcpp::Node
{
public:
  SafetyGate() : Node("safety_gate")
  {
    command_timeout_s_ = declare_parameter<double>("command_timeout_s", 0.35);
    heartbeat_timeout_s_ = declare_parameter<double>("heartbeat_timeout_s", 0.75);
    sensor_timeout_s_ = declare_parameter<double>("sensor_timeout_s", 0.75);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 30.0);
    zero_epsilon_ = declare_parameter<double>("zero_epsilon", 1e-4);
    future_tolerance_s_ = declare_parameter<double>("future_tolerance_s", 0.05);
    require_scan_ = declare_parameter<bool>("require_scan", true);
    require_odom_ = declare_parameter<bool>("require_odom", true);
    command_topic_ = declare_parameter<std::string>("command_topic", "/safety/cmd_vel_in");
    output_topic_ = declare_parameter<std::string>("output_topic", "/safety/cmd_vel_out");
    expected_command_publisher_ = declare_parameter<std::string>(
      "expected_command_publisher", "");
    heartbeat_topic_ = declare_parameter<std::string>("heartbeat_topic", "/safety/heartbeat");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    emergency_stop_topic_ =
      declare_parameter<std::string>("emergency_stop_topic", "/safety/emergency_stop");
    if (output_topic_ == "/cmd_vel" && expected_command_publisher_ != "collision_monitor") {
      throw std::invalid_argument("Motor output requires the collision_monitor command owner");
    }

    if (!(std::isfinite(command_timeout_s_) && command_timeout_s_ > 0 &&
      std::isfinite(heartbeat_timeout_s_) && heartbeat_timeout_s_ > 0 &&
      std::isfinite(sensor_timeout_s_) && sensor_timeout_s_ > 0 &&
      std::isfinite(publish_rate_hz_) && publish_rate_hz_ > 0 &&
      std::isfinite(zero_epsilon_) && zero_epsilon_ >= 0 &&
      std::isfinite(future_tolerance_s_) && future_tolerance_s_ >= 0))
    {
      throw std::invalid_argument("Safety-gate timeouts/rate must be positive and zero_epsilon nonnegative");
    }

    output_ = create_publisher<geometry_msgs::msg::TwistStamped>(output_topic_, 1);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/safety/health", rclcpp::QoS(1).reliable().transient_local());
    command_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      command_topic_, 1, [this](geometry_msgs::msg::TwistStamped::SharedPtr message,
        const rclcpp::MessageInfo & info) {
        const auto & v = message->twist;
        if (!stamp_fresh(message->header.stamp, command_timeout_s_) ||
          !std::isfinite(v.linear.x) || !std::isfinite(v.angular.z) ||
          v.linear.y != 0.0 || v.linear.z != 0.0 ||
          v.angular.x != 0.0 || v.angular.y != 0.0)
        {
          invalidate_command("invalid or expired monitored command");
          return;
        }
        const auto & source = info.get_rmw_message_info().publisher_gid.data;
        std::copy_n(source, command_gid_.size(), command_gid_.begin());
        last_command_ = *message;
        command_seen_ = true;
        command_at_ = SteadyClock::now();
      });
    heartbeat_sub_ = create_subscription<std_msgs::msg::Bool>(
      heartbeat_topic_, 1, [this](std_msgs::msg::Bool::SharedPtr message) {
        heartbeat_seen_ = message->data;
        heartbeat_at_ = SteadyClock::now();
        if (!message->data) invalidate_command("upstream heartbeat unhealthy");
      });
    emergency_stop_sub_ = create_subscription<std_msgs::msg::Bool>(
      emergency_stop_topic_, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::SharedPtr message) {
        emergency_stop_ = message->data;
        if (message->data) invalidate_command("emergency stop asserted");
      });
    if (require_scan_) {
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::SharedPtr message) {
          if (stamp_fresh(message->header.stamp, sensor_timeout_s_)) {
            scan_at_ = SteadyClock::now();
            scan_stamp_ = message->header.stamp;
          }
        });
    }
    if (require_odom_) {
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr message) {
          if (stamp_fresh(message->header.stamp, sensor_timeout_s_)) {
            odom_at_ = SteadyClock::now();
            odom_stamp_ = message->header.stamp;
          }
        });
    }
    disarm_service_ = create_service<std_srvs::srv::Trigger>(
      "~/disarm", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        invalidate_command("operator disarmed");
        response->success = true;
        response->message = core_.reason();
      });
    clear_fault_service_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_fault", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = core_.clear_fault(freshness());
        response->message = core_.reason();
      });
    arm_service_ = create_service<std_srvs::srv::Trigger>(
      "~/arm", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = core_.arm(freshness(), command_seen_ && is_zero(last_command_, zero_epsilon_));
        response->message = core_.reason();
      });
    arm_if_safe_service_ = create_service<std_srvs::srv::Trigger>(
      "~/arm_if_safe", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        // Make the two-step operator acknowledgement practical without
        // relaxing any freshness check.  Both transitions see the same,
        // real monitored zero and no command is manufactured here.
        const auto health = freshness();
        const bool cleared = core_.clear_fault(health);
        response->success = cleared && core_.arm(
          health, command_seen_ && is_zero(last_command_, zero_epsilon_));
        response->message = core_.reason();
      });
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_hz_)),
      std::bind(&SafetyGate::tick, this));
    RCLCPP_WARN(get_logger(), "Safety gate starts FAULTED: clear fault and arm explicitly; output is fail-closed.");
  }

private:
  void invalidate_command(const std::string & reason)
  {
    command_seen_ = false;
    core_.disarm(reason);
    publish_stop();
  }

  bool stamp_fresh(const builtin_interfaces::msg::Time & stamp, double timeout) const
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
      (stamp.sec == 0 && stamp.nanosec == 0))
    {
      return false;
    }
    const double age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
    return age >= -future_tolerance_s_ && age <= timeout;
  }

  static bool fresh(SteadyClock::time_point stamp, double timeout)
  {
    return stamp != SteadyClock::time_point{} &&
           SteadyClock::now() - stamp <= std::chrono::duration<double>(timeout);
  }

  asn_safety::Freshness freshness() const
  {
    return {
      command_seen_ && fresh(command_at_, command_timeout_s_) &&
      stamp_fresh(last_command_.header.stamp, command_timeout_s_) && command_owner_ok(),
      heartbeat_seen_ && fresh(heartbeat_at_, heartbeat_timeout_s_),
      !require_scan_ || (fresh(scan_at_, sensor_timeout_s_) &&
        stamp_fresh(scan_stamp_, sensor_timeout_s_)),
      !require_odom_ || (fresh(odom_at_, sensor_timeout_s_) &&
        stamp_fresh(odom_stamp_, sensor_timeout_s_)),
      emergency_stop_};
  }

  bool command_owner_ok() const
  {
    if (expected_command_publisher_.empty()) return true;
    const auto endpoints = get_publishers_info_by_topic(command_topic_);
    return endpoints.size() == 1 && endpoints.front().node_namespace() == "/" &&
           endpoints.front().node_name() == expected_command_publisher_ &&
           endpoints.front().endpoint_gid() == command_gid_;
  }

  void publish_stop()
  {
    geometry_msgs::msg::TwistStamped stop;
    stop.header.stamp = now();
    output_->publish(stop);
  }

  void publish_health(const asn_safety::Freshness & health, bool forwarding)
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "asn_safety/gate";
    status.hardware_id = "turtlebot4-pi";
    status.level = forwarding ? diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = core_.reason();
    const auto state = core_.state() == asn_safety::GateState::ARMED ? "ARMED" :
      (core_.state() == asn_safety::GateState::STANDBY ? "STANDBY" : "FAULT");
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
      };
    add("state", state);
    add("command_fresh", health.command ? "true" : "false");
    add("heartbeat_fresh", health.heartbeat ? "true" : "false");
    add("scan_fresh", health.scan ? "true" : "false");
    add("odom_fresh", health.odom ? "true" : "false");
    add("emergency_stop", health.emergency_stop ? "true" : "false");
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(status);
    diagnostics_->publish(array);
  }

  void tick()
  {
    const auto health = freshness();
    const bool forwarding = core_.evaluate(health);
    if (forwarding && command_seen_) {
      output_->publish(last_command_);
    } else {
      publish_stop();
    }
    publish_health(health, forwarding);
  }

  asn_safety::GateCore core_;
  double command_timeout_s_{0.35};
  double heartbeat_timeout_s_{0.75};
  double sensor_timeout_s_{0.75};
  double publish_rate_hz_{30.0};
  double zero_epsilon_{1e-4};
  double future_tolerance_s_{0.05};
  bool require_scan_{true};
  bool require_odom_{true};
  bool command_seen_{false};
  bool heartbeat_seen_{false};
  bool emergency_stop_{false};
  SteadyClock::time_point command_at_{};
  SteadyClock::time_point heartbeat_at_{};
  SteadyClock::time_point scan_at_{};
  SteadyClock::time_point odom_at_{};
  builtin_interfaces::msg::Time scan_stamp_;
  builtin_interfaces::msg::Time odom_stamp_;
  geometry_msgs::msg::TwistStamped last_command_;
  std::string command_topic_;
  std::string expected_command_publisher_;
  std::array<uint8_t, RMW_GID_STORAGE_SIZE> command_gid_{};
  std::string output_topic_;
  std::string heartbeat_topic_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string emergency_stop_topic_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr output_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr heartbeat_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_fault_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_if_safe_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disarm_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyGate>());
  rclcpp::shutdown();
  return 0;
}
