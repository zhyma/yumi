#include "guard.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace yumi_velocity_controller
{
namespace
{
const Joints zero{};
const Joints moving{rad, 0, 0, 0, 0, 0, 0, -rad};
class Watchdog : public ::testing::Test
{
protected:
  Guard guard;
  Joints position{};
  Nanoseconds now = 1000 * ms;

  void tick(Request request = Request::None, Sample sample = {})
  {
    guard.tick(now, position, sample, request);
  }

  void wait(int ticks)
  {
    for (int i = 0; i < ticks; ++i) {
      now += 4 * ms;
      tick();
    }
  }

  void arm()
  {
    guard.activate();
    tick();
    wait(75);
    ASSERT_EQ(guard.state(), State::Disabled);
    tick(Request::Enable);
    ASSERT_EQ(guard.state(), State::Ready);
  }

  void run()
  {
    arm();
    now += 4 * ms;
    tick(Request::None, {now, now, 1, zero});
    now += 4 * ms;
    tick(Request::None, {now, now, 2, moving});
    ASSERT_EQ(guard.output(), moving);
  }
};

TEST_F(Watchdog, RequiresContinuousQuietFeedbackAndManualEnable)
{
  guard.activate();
  tick();
  wait(70);
  position[13] = .1 * rad;
  wait(10);
  tick(Request::Enable);
  EXPECT_EQ(guard.state(), State::Settling);
  now += 310 * ms;
  tick(Request::Enable);
  EXPECT_EQ(guard.state(), State::Settling);
  wait(75);
  tick(Request::None, {now, now, 1, moving});
  EXPECT_EQ(guard.state(), State::Disabled);
  EXPECT_EQ(guard.output(), zero);
}

TEST_F(Watchdog, StartupRangeAppliesToEveryAxisUntilEnable)
{
  guard.activate();
  tick();
  wait(75);
  position.fill(.099 * rad);
  wait(1);
  EXPECT_EQ(guard.state(), State::Disabled);
  position[0] = .1 * rad;
  wait(1);
  EXPECT_EQ(guard.state(), State::Settling);
  EXPECT_EQ(guard.output(), zero);
}

TEST_F(Watchdog, StopAndFaultKeepStrictQuietRange)
{
  for (const bool fault : {false, true}) {
    guard = Guard{};
    position = {};
    run();
    if (fault) {wait(25);} else {tick(Request::Stop);}
    wait(70);
    position[13] = .031 * rad;
    wait(10);
    EXPECT_EQ(guard.state(), fault ? State::Braking : State::Stopping);
    wait(75);
    EXPECT_EQ(guard.state(), fault ? State::Fault : State::Disabled);
  }
}

TEST_F(Watchdog, NoPreEnableOrNonzeroFirstFrame)
{
  arm();
  now += 4 * ms;
  tick(Request::None, {now - 5 * ms, now, 1, zero});
  tick(Request::None, {now, now, 2, moving});
  EXPECT_EQ(guard.state(), State::Ready);
  EXPECT_EQ(guard.output(), zero);
  wait(24);
  EXPECT_EQ(guard.reason(), Reason::Timeout);
}

TEST_F(Watchdog, Exact100msBoundaryEvenWhenFreshCommandArrivesLate)
{
  run();
  now += 100 * ms - 1;
  tick();
  EXPECT_EQ(guard.output(), moving);
  ++now;
  tick(Request::None, {now, now, 3, moving});
  EXPECT_EQ(guard.output(), zero);
  EXPECT_EQ(guard.reason(), Reason::Timeout);
  EXPECT_EQ(guard.state(), State::Braking);
}

TEST_F(Watchdog, DuplicateReorderedAndFutureSamplesDoNotExtendDeadline)
{
  run();
  const auto last = now;
  now += 30 * ms;
  tick(Request::None, {now, now, 2, zero});
  tick(Request::None, {now, now, 1, zero});
  tick(Request::None, {last, now, 3, zero});
  tick(Request::None, {last-1, now, 4, zero});
  tick(Request::None, {now, now-1, 5, zero});
  EXPECT_EQ(guard.output(), moving);
  now = last + 100 * ms;
  tick();
  EXPECT_EQ(guard.reason(), Reason::Timeout);
  EXPECT_EQ(guard.output(), zero);
}

TEST_F(Watchdog, AgeIncludesTransportDelay)
{
  run();
  now += 80 * ms;
  tick(Request::None, {now - 70 * ms, now, 3, moving});
  now += 30 * ms;
  tick();
  EXPECT_EQ(guard.reason(), Reason::Timeout);
}

TEST_F(Watchdog, FreshConstantInputHasNoSessionDurationOrRelativeTravelCap)
{
  run();
  for (unsigned i = 3; i < 20003; ++i) {
    now += 4 * ms;
    position[0] += rad * .004;
    tick(Request::None, {now, now, i, moving});
    ASSERT_EQ(guard.output(), moving);
  }
  EXPECT_EQ(guard.state(), State::Running);
}

TEST_F(Watchdog, LockedUntilSettledResetAndNewEnable)
{
  run();
  wait(25);
  tick(Request::Reset);
  EXPECT_EQ(guard.state(), State::Braking);
  wait(76);
  ASSERT_EQ(guard.state(), State::Fault);
  tick(Request::Enable, {now, now, 3, moving});
  EXPECT_EQ(guard.state(), State::Fault);
  guard.activate();
  wait(76);
  EXPECT_EQ(guard.state(), State::Fault);
  tick(Request::Reset);
  ASSERT_EQ(guard.state(), State::Disabled);
  const Sample old{now, now, 4, moving};
  wait(1);
  tick(Request::Enable);
  wait(1);
  tick(Request::None, old);
  EXPECT_EQ(guard.state(), State::Ready);
  EXPECT_EQ(guard.output(), zero);
}

TEST_F(Watchdog, InvalidOrExcessiveSpeedStopsBothArms)
{
  for (double v : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), 1.01 * rad, -1.01 * rad})
  {
    guard = Guard{};
    run();
    auto bad = moving;
    bad[13] = v;
    now += ms;
    tick(Request::None, {now, now, 3, bad});
    EXPECT_EQ(guard.output(), zero);
    EXPECT_EQ(guard.reason(), Reason::InvalidVelocity);
  }
}

TEST_F(Watchdog, InvalidFeedbackLatchesBothArms)
{
  run();
  position[0] = std::numeric_limits<double>::quiet_NaN();
  tick();
  EXPECT_EQ(guard.output(), zero);
  EXPECT_EQ(guard.reason(), Reason::InvalidFeedback);
  wait(100);
  EXPECT_EQ(guard.state(), State::Braking);
}

TEST_F(Watchdog, NormalStopRequiresNewEnableAndCannotClearFault)
{
  run();
  tick(Request::Stop);
  EXPECT_EQ(guard.output(), zero);
  wait(76);
  EXPECT_EQ(guard.state(), State::Disabled);
  run();
  wait(25);
  tick(Request::Stop);
  wait(76);
  EXPECT_EQ(guard.state(), State::Fault);
}
}  // namespace
}  // namespace yumi_velocity_controller
