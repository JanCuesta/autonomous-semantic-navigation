#include <chrono>
#include <memory>
#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;
using GetState = lifecycle_msgs::srv::GetState;
using Clock = std::chrono::steady_clock;

class Nav2Heartbeat : public rclcpp::Node
{
public:
  Nav2Heartbeat() : Node("nav2_heartbeat")
  {
    topic_ = declare_parameter<std::string>("heartbeat_topic", "/safety/heartbeat");
    period_s_ = declare_parameter<double>("period_s", 0.20);
    timeout_s_ = declare_parameter<double>("response_timeout_s", 0.75);
    nodes_ = declare_parameter<std::vector<std::string>>(
      "required_lifecycle_nodes",
      {"controller_server", "velocity_smoother", "collision_monitor"});
    if (!std::isfinite(period_s_) || !std::isfinite(timeout_s_) ||
      period_s_ <= 0.0 || timeout_s_ <= 0.0 || nodes_.empty())
    {
      throw std::invalid_argument("period, timeout, and required lifecycle nodes must be positive/nonempty");
    }
    publisher_ = create_publisher<std_msgs::msg::Bool>(topic_, rclcpp::QoS(1).reliable());
    for (const auto & node : nodes_) {
      clients_[node] = create_client<GetState>(node + "/get_state");
    }
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(period_s_)),
      std::bind(&Nav2Heartbeat::tick, this));
  }

private:
  void tick()
  {
    const auto current = Clock::now();
    const auto timeout = std::chrono::duration<double>(timeout_s_);
    for (const auto & node : nodes_) {
      const auto & client = clients_.at(node);
      auto pending = pending_.find(node);
      if (pending != pending_.end() && current - pending->second.sent_at > timeout) {
        client->remove_pending_request(pending->second.id);
        pending_.erase(pending);
        active_[node] = false;
      }
      if (!client->service_is_ready()) {
        active_[node] = false;
        continue;
      }
      if (pending_.count(node)) {
        continue;
      }
      try {
        auto request = client->async_send_request(std::make_shared<GetState::Request>(),
          [this, node, current, timeout](rclcpp::Client<GetState>::SharedFuture result) {
            pending_.erase(node);
            try {
              active_[node] = Clock::now() - current <= timeout &&
                result.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
              response_at_[node] = Clock::now();
            } catch (const std::exception &) {
              active_[node] = false;
            }
          });
        pending_[node] = {request.request_id, current};
      } catch (const std::exception &) {
        active_[node] = false;
      }
    }
    bool healthy = true;
    for (const auto & node : nodes_) {
      healthy = healthy && active_[node] && current - response_at_[node] <= timeout;
    }
    std_msgs::msg::Bool heartbeat;
    heartbeat.data = healthy;
    publisher_->publish(heartbeat);
  }

  std::string topic_;
  double period_s_{0.20};
  double timeout_s_{0.75};
  std::vector<std::string> nodes_;
  std::unordered_map<std::string, rclcpp::Client<GetState>::SharedPtr> clients_;
  std::unordered_map<std::string, bool> active_;
  struct Pending
  {
    int64_t id;
    Clock::time_point sent_at;
  };
  std::unordered_map<std::string, Pending> pending_;
  std::unordered_map<std::string, Clock::time_point> response_at_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Nav2Heartbeat>());
  rclcpp::shutdown();
  return 0;
}
