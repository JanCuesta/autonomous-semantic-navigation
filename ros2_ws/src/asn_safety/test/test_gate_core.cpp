#include <gtest/gtest.h>

#include "asn_safety/gate_core.hpp"

namespace
{
asn_safety::Freshness healthy()
{
  return {true, true, true, true, false};
}
}  // namespace

TEST(GateCore, StartsFaultedAndRequiresHealthyExplicitRecovery)
{
  asn_safety::GateCore gate;
  EXPECT_EQ(gate.state(), asn_safety::GateState::FAULT);
  EXPECT_FALSE(gate.clear_fault({true, false, true, true, false}));
  EXPECT_EQ(gate.state(), asn_safety::GateState::FAULT);
  EXPECT_TRUE(gate.clear_fault(healthy()));
  EXPECT_EQ(gate.state(), asn_safety::GateState::STANDBY);
  EXPECT_FALSE(gate.arm(healthy(), false));
  EXPECT_TRUE(gate.arm(healthy(), true));
  EXPECT_TRUE(gate.evaluate(healthy()));
}

TEST(GateCore, AnyHealthFailureLatchesFaultAndStopsForwarding)
{
  asn_safety::GateCore gate;
  ASSERT_TRUE(gate.clear_fault(healthy()));
  ASSERT_TRUE(gate.arm(healthy(), true));

  auto stale_scan = healthy();
  stale_scan.scan = false;
  EXPECT_FALSE(gate.evaluate(stale_scan));
  EXPECT_EQ(gate.state(), asn_safety::GateState::FAULT);
  EXPECT_EQ(gate.reason(), "scan stale");
  EXPECT_FALSE(gate.evaluate(healthy()));
}

TEST(GateCore, EmergencyStopCannotBeClearedUntilReleased)
{
  asn_safety::GateCore gate;
  auto estop = healthy();
  estop.emergency_stop = true;
  EXPECT_FALSE(gate.clear_fault(estop));
  EXPECT_EQ(gate.reason(), "emergency stop asserted");
  EXPECT_TRUE(gate.clear_fault(healthy()));
  EXPECT_EQ(gate.state(), asn_safety::GateState::STANDBY);
}
