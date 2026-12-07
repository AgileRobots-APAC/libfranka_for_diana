// Copyright (c) 2026 Agile Robots SE
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <gtest/gtest.h>

#include <franka/rate_limiting.h>
#include <franka/robot_limits.h>

#include "helpers.h"
#include "mock_server.h"
#include "network.h"
#include "robot_impl.h"

using namespace franka;  // NOLINT(google-build-using-namespace)

namespace {

struct ImplWithAccess : public Robot::Impl {
  using Robot::Impl::Impl;
};

}  // namespace

TEST(RobotLimitsTests, Diana3Values) {
  const RateLimits& limits = rateLimitsFor(ArmType::kDiana3);
  EXPECT_DOUBLE_EQ(limits.max_translational_velocity, 1.5 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_translational_acceleration, 4.5 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_translational_jerk, 2500 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_rotational_velocity, 3.14159265359 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_elbow_velocity, 2.6179938780 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.min_elbow_velocity, -limits.max_elbow_velocity);
  EXPECT_DOUBLE_EQ(limits.max_joint_jerk[6], 5500.0 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_joint_acceleration[6], 11.519173062 - kLimitEps);
}

TEST(RobotLimitsTests, Diana7Values) {
  const RateLimits& limits = rateLimitsFor(ArmType::kDiana7);
  EXPECT_DOUBLE_EQ(limits.max_translational_velocity, 2.0 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_translational_jerk, 3000.0 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_rotational_velocity, 3.14159265359 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_elbow_jerk, 5500 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_joint_jerk[4], 7000.0 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_joint_acceleration[4], 14.137166941 - kLimitEps);
}

TEST(RobotLimitsTests, Diana7G2Values) {
  const RateLimits& limits = rateLimitsFor(ArmType::kDiana7G2);
  EXPECT_DOUBLE_EQ(limits.max_translational_jerk, 5000.0 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_rotational_velocity, 4.188790205 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_elbow_jerk, 6500 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_joint_jerk[4], 6500.0 - kLimitEps);
  EXPECT_DOUBLE_EQ(limits.max_joint_acceleration[4], 12.566370614 - kLimitEps);
}

TEST(RobotLimitsTests, TorqueRateIsSharedAndTolerancesAreEps) {
  for (ArmType arm : {ArmType::kDiana3, ArmType::kDiana7, ArmType::kDiana7G2}) {
    const RateLimits& limits = rateLimitsFor(arm);
    EXPECT_DOUBLE_EQ(limits.max_torque_rate[0], 5000 - kLimitEps) << toString(arm);
    EXPECT_DOUBLE_EQ(limits.max_torque_rate[6], 2000 - kLimitEps) << toString(arm);
    for (double tolerance : limits.joint_velocity_limits_tolerance) {
      EXPECT_DOUBLE_EQ(tolerance, kLimitEps) << toString(arm);
    }
  }
}

TEST(RobotLimitsTests, ModelsHaveDistinctLimits) {
  EXPECT_NE(&rateLimitsFor(ArmType::kDiana3), &rateLimitsFor(ArmType::kDiana7));
  EXPECT_NE(rateLimitsFor(ArmType::kDiana3).max_translational_velocity,
            rateLimitsFor(ArmType::kDiana7).max_translational_velocity);
  EXPECT_NE(rateLimitsFor(ArmType::kDiana7).max_rotational_velocity,
            rateLimitsFor(ArmType::kDiana7G2).max_rotational_velocity);
}

TEST(RobotLimitsTests, UnknownModelThrows) {
  EXPECT_THROW(rateLimitsFor(static_cast<ArmType>(42)), std::invalid_argument);
}

TEST(RobotLimitsTests, RobotImplUsesLimitsOfItsArmType) {
  for (ArmType arm : {ArmType::kDiana3, ArmType::kDiana7, ArmType::kDiana7G2}) {
    setMockRobotType(toString(arm));
    RobotMockServer server;
    ImplWithAccess impl(
        std::make_unique<Network>("127.0.0.1", research_interface::robot::kCommandPort), 0, arm,
        RealtimeConfig::kIgnore);
    EXPECT_EQ(&impl.rateLimits(), &rateLimitsFor(arm)) << toString(arm);
  }
}

namespace {

// Restores the default robot type of the mock server after a test.
struct MockRobotTypeGuard {
  ~MockRobotTypeGuard() { setMockRobotType("diana7"); }
};

}  // namespace

TEST(ArmTypeCheckTests, MismatchingArmTypeThrows) {
  MockRobotTypeGuard guard;
  setMockRobotType("diana3");
  RobotMockServer server;
  EXPECT_THROW(ImplWithAccess(
                   std::make_unique<Network>("127.0.0.1", research_interface::robot::kCommandPort),
                   0, ArmType::kDiana7, RealtimeConfig::kIgnore),
               ArmTypeMismatchException);
}

TEST(ArmTypeCheckTests, EveryArmTypeIsCheckedAgainstTheRobot) {
  MockRobotTypeGuard guard;
  for (ArmType robot : {ArmType::kDiana3, ArmType::kDiana7, ArmType::kDiana7G2}) {
    for (ArmType requested : {ArmType::kDiana3, ArmType::kDiana7, ArmType::kDiana7G2}) {
      setMockRobotType(toString(robot));
      RobotMockServer server;
      auto create = [&] {
        ImplWithAccess impl(
            std::make_unique<Network>("127.0.0.1", research_interface::robot::kCommandPort), 0,
            requested, RealtimeConfig::kIgnore);
      };
      if (robot == requested) {
        EXPECT_NO_THROW(create()) << toString(requested) << " vs " << toString(robot);
      } else {
        EXPECT_THROW(create(), ArmTypeMismatchException)
            << toString(requested) << " vs " << toString(robot);
      }
    }
  }
}

TEST(ArmTypeCheckTests, RobotTypeComparisonIgnoresCaseAndWhitespace) {
  MockRobotTypeGuard guard;
  for (const char* robot_type : {"Diana7", "DIANA7", " diana7 "}) {
    setMockRobotType(robot_type);
    RobotMockServer server;
    EXPECT_NO_THROW(ImplWithAccess(
        std::make_unique<Network>("127.0.0.1", research_interface::robot::kCommandPort), 0,
        ArmType::kDiana7, RealtimeConfig::kIgnore))
        << robot_type;
  }
  // Only case and whitespace are ignored: a different robot is still rejected.
  setMockRobotType("Diana7G2");
  RobotMockServer server;
  EXPECT_THROW(ImplWithAccess(
                   std::make_unique<Network>("127.0.0.1", research_interface::robot::kCommandPort),
                   0, ArmType::kDiana7, RealtimeConfig::kIgnore),
               ArmTypeMismatchException);
}

TEST(ArmTypeCheckTests, UnknownRobotTypeIsRejected) {
  MockRobotTypeGuard guard;
  setMockRobotType("fr3");
  RobotMockServer server;
  EXPECT_THROW(ImplWithAccess(
                   std::make_unique<Network>("127.0.0.1", research_interface::robot::kCommandPort),
                   0, ArmType::kDiana3, RealtimeConfig::kIgnore),
               ArmTypeMismatchException);
}
