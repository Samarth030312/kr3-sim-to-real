#include <gtest/gtest.h>

#include <limits>
#include <memory>

#include "kr3_supervisor/supervisor_core.hpp"

using kr3_supervisor::allowed;
using kr3_supervisor::Mode;
using kr3_supervisor::Supervisor;
using kr3_supervisor::SupervisorConfig;
using kr3_supervisor::TransitionRefused;

namespace
{
struct Fixture
{
  double t{0.0};
  std::unique_ptr<Supervisor> s;
  explicit Fixture(SupervisorConfig cfg = {})
  {
    s = std::make_unique<Supervisor>(cfg, [this] {return t;});
  }
};

SupervisorConfig cfg(const std::string & hw = "mock", bool auto_arm = false)
{
  SupervisorConfig c;
  c.hw_mode = hw;
  c.auto_arm = auto_arm;
  return c;
}
constexpr double INF = std::numeric_limits<double>::infinity();
}  // namespace

TEST(SupervisorCore, SimLadderToShadowAndManualArm)
{
  Fixture f;
  f.s->step(true, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::LINK_OK);
  f.s->step(true, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::SHADOW);
  EXPECT_FALSE(f.s->may_command_motion());
  f.s->request(Mode::ARMED, "operator confirms", 0.01);
  EXPECT_TRUE(f.s->may_command_motion());
}

TEST(SupervisorCore, AutoArmInSim)
{
  Fixture f(cfg("mock", true));
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  EXPECT_EQ(f.s->mode(), Mode::ARMED);
}

TEST(SupervisorCore, AutoArmRefusedForReal)
{
  EXPECT_THROW(cfg("real", true).validate(), std::invalid_argument);
  EXPECT_THROW(Supervisor(cfg("real", true)), std::invalid_argument);
}

TEST(SupervisorCore, RealSpeedPolicy)
{
  auto c = cfg("real");
  c.max_speed_scaling = 0.5;
  EXPECT_THROW(c.validate(), std::invalid_argument);
  c.max_speed_scaling = 0.25;
  EXPECT_NO_THROW(c.validate());
  auto m = cfg("mock");
  m.max_speed_scaling = 1.0;
  EXPECT_NO_THROW(m.validate());
  m.max_speed_scaling = 0.0;
  EXPECT_THROW(m.validate(), std::invalid_argument);
  EXPECT_THROW(cfg("warp").validate(), std::invalid_argument);
}

TEST(SupervisorCore, RealWithoutLinkGoesSimOnly)
{
  auto c = cfg("real");
  c.watchdog_timeout_s = 0.1;
  Fixture f(c);
  f.s->step(false, INF, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::SIM_ONLY);
  f.s->step(true, INF, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::OFFLINE);
  f.s->step(true, INF, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::LINK_OK);
}

TEST(SupervisorCore, MovingAndSettle)
{
  auto c = cfg("mock", true);
  c.settle_time_s = 0.3;
  Fixture f(c);
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  f.s->step(true, 0.01, 0.5);
  EXPECT_EQ(f.s->mode(), Mode::MOVING);
  EXPECT_TRUE(f.s->may_command_motion());
  f.s->step(true, 0.01, 0.0);
  f.t = 0.2;
  f.s->step(true, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::MOVING);
  f.t = 0.31;
  f.s->step(true, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::ARMED);
}

TEST(SupervisorCore, WatchdogFaultAndAck)
{
  Fixture f(cfg("mock", true));
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  f.s->step(true, 5.0, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::FAULT);
  EXPECT_FALSE(f.s->may_command_motion());
  f.s->step(true, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::FAULT);  // never auto-recovers
  EXPECT_THROW(f.s->request(Mode::ARMED, "try to skip ack", 0.01), TransitionRefused);
  EXPECT_THROW(f.s->request(Mode::SHADOW, "ack with stale states", 9.0), TransitionRefused);
  f.s->request(Mode::SHADOW, "acknowledged on smartPAD", 0.01);
  EXPECT_EQ(f.s->mode(), Mode::SHADOW);
}

TEST(SupervisorCore, LinkLostWhileArmedFaults)
{
  Fixture f(cfg("mock", true));
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  f.s->step(false, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::FAULT);
  EXPECT_EQ(f.s->last_reason(), "link lost while armed");
}

TEST(SupervisorCore, CannotRequestInternalModesOrWithoutReason)
{
  Fixture f;
  EXPECT_THROW(f.s->request(Mode::MOVING, "x"), TransitionRefused);
  EXPECT_THROW(f.s->request(Mode::FAULT, "x"), TransitionRefused);
  EXPECT_THROW(f.s->request(Mode::LINK_OK, "  "), TransitionRefused);
}

TEST(SupervisorCore, ArmNeedsFreshStatesAndShadow)
{
  Fixture f;
  EXPECT_THROW(f.s->request(Mode::ARMED, "from offline", 0.01), TransitionRefused);
  f.s->step(true, 0.01, 0.0);
  f.s->step(true, 0.01, 0.0);
  EXPECT_THROW(f.s->request(Mode::ARMED, "stale", 3.0), TransitionRefused);
}

TEST(SupervisorCore, OnlyArmedAndMovingAllowMotion)
{
  for (Mode m : {Mode::OFFLINE, Mode::SIM_ONLY, Mode::LINK_OK, Mode::SHADOW, Mode::ARMED,
      Mode::MOVING, Mode::FAULT})
  {
    Fixture f;
    f.s->force_mode(m);
    EXPECT_EQ(f.s->may_command_motion(), m == Mode::ARMED || m == Mode::MOVING);
  }
}

TEST(SupervisorCore, EveryFaultPathLeadsOnlyToShadow)
{
  EXPECT_EQ(allowed().at(Mode::FAULT), std::set<Mode>{Mode::SHADOW});
  EXPECT_TRUE(allowed().at(Mode::ARMED).count(Mode::FAULT));
  EXPECT_TRUE(allowed().at(Mode::MOVING).count(Mode::FAULT));
  EXPECT_FALSE(allowed().at(Mode::FAULT).count(Mode::ARMED));  // a fault is acknowledged first
}

TEST(SupervisorCore, HistoryRecordsReasons)
{
  Fixture f(cfg("mock", true));
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  ASSERT_EQ(f.s->history().size(), 3u);
  EXPECT_EQ(f.s->history()[0].to, Mode::LINK_OK);
  EXPECT_EQ(f.s->history()[1].to, Mode::SHADOW);
  EXPECT_EQ(f.s->history()[2].to, Mode::ARMED);
  EXPECT_EQ(f.s->last_reason().rfind("auto-arm", 0), 0u);
}

TEST(SupervisorCore, AutoArmIsOneShot)
{
  Fixture f(cfg("mock", true));
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  ASSERT_EQ(f.s->mode(), Mode::ARMED);
  f.s->request(Mode::SHADOW, "operator disarms", 0.01);
  for (int i = 0; i < 5; ++i) {f.s->step(true, 0.01, 0.0);}
  EXPECT_EQ(f.s->mode(), Mode::SHADOW);  // never re-armed behind the operator's back
}

TEST(SupervisorCore, FaultReportOnlyWhenArmed)
{
  Fixture f;
  f.s->fault("controller failure");
  EXPECT_EQ(f.s->mode(), Mode::OFFLINE);
  f.s->force_mode(Mode::ARMED);
  f.s->fault("controller failure");
  EXPECT_EQ(f.s->mode(), Mode::FAULT);
}

TEST(SupervisorCore, ModeParsing)
{
  EXPECT_EQ(kr3_supervisor::mode_from_string(" armed "), Mode::ARMED);
  EXPECT_EQ(kr3_supervisor::mode_from_string("shadow"), Mode::SHADOW);
  EXPECT_FALSE(kr3_supervisor::mode_from_string("BANANA").has_value());
}

TEST(SupervisorCore, OperatorCanDisarmWhileMoving)
{
  // fault-injection finding (2026-11-08): a disarm request during motion was refused, leaving
  // the operator no software stop while the arm moved
  Fixture f(cfg("mock", true));
  for (int i = 0; i < 3; ++i) {f.s->step(true, 0.01, 0.0);}
  f.s->step(true, 0.01, 0.5);
  ASSERT_EQ(f.s->mode(), Mode::MOVING);
  f.s->request(Mode::SHADOW, "operator disarms mid-motion", 0.01);
  EXPECT_EQ(f.s->mode(), Mode::SHADOW);
  EXPECT_FALSE(f.s->may_command_motion());
  // the arm still coasting must not bring motion back, and auto-arm stays used up
  f.t = 1.0;
  f.s->step(true, 0.01, 0.5);
  f.t = 5.0;
  f.s->step(true, 0.01, 0.0);
  EXPECT_EQ(f.s->mode(), Mode::SHADOW);
  EXPECT_FALSE(f.s->may_command_motion());
}
