#pragma once

#include <string>

namespace asn_safety
{

enum class GateState { FAULT, STANDBY, ARMED };

struct Freshness
{
  bool command{false};
  bool heartbeat{false};
  bool scan{true};
  bool odom{true};
  bool emergency_stop{false};
};

class GateCore
{
public:
  void disarm(const std::string & reason)
  {
    state_ = GateState::FAULT;
    reason_ = reason;
  }

  bool clear_fault(const Freshness & health)
  {
    if (!healthy(health)) {
      reason_ = reason_for(health);
      return false;
    }
    state_ = GateState::STANDBY;
    reason_ = "awaiting explicit arm";
    return true;
  }

  bool arm(const Freshness & health, bool command_is_zero)
  {
    if (state_ == GateState::FAULT || !healthy(health) || !command_is_zero) {
      if (!healthy(health)) {
        reason_ = reason_for(health);
      } else if (!command_is_zero) {
        reason_ = "non-zero command while arming";
      } else {
        reason_ = "clear fault before arming";
      }
      return false;
    }
    state_ = GateState::ARMED;
    reason_ = "armed";
    return true;
  }

  bool evaluate(const Freshness & health)
  {
    if (!healthy(health)) {
      disarm(reason_for(health));
      return false;
    }
    return state_ == GateState::ARMED;
  }

  GateState state() const { return state_; }
  const std::string & reason() const { return reason_; }

private:
  static bool healthy(const Freshness & health)
  {
    return health.command && health.heartbeat && health.scan && health.odom &&
           !health.emergency_stop;
  }

  static std::string reason_for(const Freshness & health)
  {
    if (health.emergency_stop) return "emergency stop asserted";
    if (!health.command) return "command stream stale";
    if (!health.heartbeat) return "upstream heartbeat missing or unhealthy";
    if (!health.scan) return "scan stale";
    if (!health.odom) return "odometry stale";
    return "unknown safety failure";
  }

  GateState state_{GateState::FAULT};
  std::string reason_{"initial fail-closed state"};
};

}  // namespace asn_safety
