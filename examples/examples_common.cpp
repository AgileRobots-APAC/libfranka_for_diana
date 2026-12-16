// Copyright (c) 2023 Franka Robotics GmbH
// Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type example profiles)
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include "examples_common.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <franka/exception.h>
#include <franka/robot.h>

namespace {

// Pi, used to write the joint angles of the profiles below in radians (e.g. kPi / 4 = 45 degrees).
// M_PI is not used because it is a POSIX extension, not part of standard C++.
constexpr double kPi = 3.14159265358979323846;

constexpr ArmProfile kDiana3Profile{franka::ArmType::kDiana3,
                                    "diana3",
                                    {0, -kPi / 4, 0, 3 * kPi / 4, 0, kPi / 2, kPi / 4},
                                    {0, -kPi / 4, 0, kPi / 2, 0, kPi / 2, kPi / 4},
                                    {600, 600, 400, 100, 100, 100, 100},
                                    {600, 600, 600, 200, 200, 200},
                                    {600.0, 600.0, 400.0, 100.0, 100.0, 100.0, 100.0},
                                    {20.0, 20.0, 10.0, 10.0, 5.0, 5.0, 5.0},
                                    0.2,
                                    0.5,
                                    kPi / 16.0,
                                    {0.0, 0.0, 0.0, -1.0, 1.0, 1.0, 1.0},
                                    -1.0,
                                    1.0,
                                    -0.5,
                                    1.0,
                                    300.0,
                                    20.0,
                                    20.0};

// Joint 6 of the Diana7 points to the opposite direction than on the Diana3 / Diana7G2.
constexpr ArmProfile kDiana7Profile{franka::ArmType::kDiana7,
                                    "diana7",
                                    {0, -kPi / 4, 0, 3 * kPi / 4, 0, -kPi / 2, kPi / 4},
                                    {0, -kPi / 4, 0, kPi / 2, 0, -kPi / 2, kPi / 4},
                                    {2000, 2000, 2000, 1000, 700, 700, 700},
                                    {6000, 6000, 6000, 1000, 1000, 1000},
                                    {600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0},
                                    {50.0, 50.0, 50.0, 50.0, 30.0, 25.0, 15.0},
                                    1.0,
                                    2.0,
                                    kPi / 16.0,
                                    {0.0, 0.0, 0.0, -0.5, 1.0, 1.0, 1.0},
                                    -0.5,
                                    1.0,
                                    -0.5,
                                    0.5,
                                    150.0,
                                    10.0,
                                    30.0};

constexpr ArmProfile kDiana7G2Profile{franka::ArmType::kDiana7G2,
                                      "diana7g2",
                                      {0, -kPi / 4, 0, 3 * kPi / 4, 0, kPi / 2, kPi / 4},
                                      {0, -kPi / 4, 0, kPi / 2, 0, kPi / 2, kPi / 4},
                                      {2000, 2000, 2000, 1000, 700, 700, 700},
                                      {6000, 6000, 6000, 1000, 1000, 1000},
                                      {600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0},
                                      {50.0, 50.0, 50.0, 50.0, 30.0, 25.0, 15.0},
                                      1.0,
                                      2.0,
                                      kPi / 20.0,
                                      {0.0, 0.0, 0.0, -0.5, 1.0, 1.0, 1.0},
                                      -0.5,
                                      1.0,
                                      -0.5,
                                      0.5,
                                      150.0,
                                      10.0,
                                      30.0};

// Guard against Franka style poses sneaking into a profile: on a Diana, joint 4 is positive in the
// ready poses (the Franka ready pose has q4 = -3 * pi / 4).
static_assert(kDiana3Profile.q_ready[3] > 0 && kDiana3Profile.q_ready_motion_with_control[3] > 0,
              "Diana joint 4 direction is opposite to Franka");
static_assert(kDiana7Profile.q_ready[3] > 0 && kDiana7Profile.q_ready_motion_with_control[3] > 0,
              "Diana joint 4 direction is opposite to Franka");
static_assert(kDiana7G2Profile.q_ready[3] > 0 &&
                  kDiana7G2Profile.q_ready_motion_with_control[3] > 0,
              "Diana joint 4 direction is opposite to Franka");

}  // namespace

const ArmProfile& armProfile(franka::ArmType arm_type) {
  switch (arm_type) {
    case franka::ArmType::kDiana3:
      return kDiana3Profile;
    case franka::ArmType::kDiana7:
      return kDiana7Profile;
    case franka::ArmType::kDiana7G2:
      return kDiana7G2Profile;
  }
  throw std::invalid_argument("Unknown arm type");
}

bool parseExampleArgs(int argc,
                      char** argv,
                      int extra_arguments,
                      const std::string& extra_usage,
                      ExampleArgs* args) {
  const ArmProfile* profiles[] = {&kDiana3Profile, &kDiana7Profile, &kDiana7G2Profile};

  // Remove "--ignore-realtime" from argv, wherever it is.
  args->realtime_config = franka::RealtimeConfig::kEnforce;
  int kept = 1;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--ignore-realtime") {
      args->realtime_config = franka::RealtimeConfig::kIgnore;
    } else {
      argv[kept++] = argv[i];
    }
  }
  argv[kept] = nullptr;  // kept <= argc, and argv[argc] always exists
  argc = kept;

  if (argc != 3 + extra_arguments) {
    std::cerr << "Usage: " << argv[0] << " <arm-type> <robot-hostname>"
              << (extra_usage.empty() ? "" : " ") << extra_usage << " [--ignore-realtime]"
              << std::endl
              << "arm-type is one of: diana3, diana7, diana7g2" << std::endl
              << "Real-time is enforced unless --ignore-realtime is given." << std::endl;
    return false;
  }
  for (const ArmProfile* profile : profiles) {
    if (std::string(argv[1]) == profile->name) {
      args->arm_type = profile->arm_type;
      args->profile = profile;
      args->hostname = argv[2];
      return true;
    }
  }
  std::cerr << "Unknown arm type '" << argv[1] << "'. Use one of: diana3, diana7, diana7g2"
            << std::endl;
  return false;
}

void validateJointGoal(const std::array<double, 7>& q_goal) {
  if (q_goal[3] < 0) {
    throw std::invalid_argument(
        "Joint 4 goal is negative. The joint 4 direction of Diana arms is opposite to Franka "
        "robots; refusing to move to a Franka style pose.");
  }
}

void setDefaultBehavior(franka::Robot& robot, const ArmProfile& profile) {
  robot.setCollisionBehavior(
      {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}}, {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
      {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}}, {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
      {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}}, {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
      {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}}, {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}});
  robot.setJointImpedance(profile.joint_impedance);
  robot.setCartesianImpedance(profile.cartesian_impedance);
}

MotionGenerator::MotionGenerator(double speed_factor, const std::array<double, 7>& q_goal)
    : q_goal_(q_goal.data()) {
  dq_max_ *= speed_factor;
  ddq_max_start_ *= speed_factor;
  ddq_max_goal_ *= speed_factor;
  dq_max_sync_.setZero();
  q_start_.setZero();
  delta_q_.setZero();
  t_1_sync_.setZero();
  t_2_sync_.setZero();
  t_f_sync_.setZero();
  q_1_.setZero();
}

bool MotionGenerator::calculateDesiredValues(double time, Vector7d* delta_q_d) const {
  Vector7i sign_delta_q;
  sign_delta_q << delta_q_.cwiseSign().cast<int>();
  Vector7d t_d = t_2_sync_ - t_1_sync_;
  Vector7d delta_t_2_sync = t_f_sync_ - t_2_sync_;
  std::array<bool, 7> joint_motion_finished{};

  for (Eigen::Index i = 0; i < 7; i++) {
    if (std::abs(delta_q_[i]) < kDeltaQMotionFinished) {
      (*delta_q_d)[i] = 0;
      joint_motion_finished[i] = true;
    } else {
      if (time < t_1_sync_[i]) {
        (*delta_q_d)[i] = -1.0 / std::pow(t_1_sync_[i], 3.0) * dq_max_sync_[i] * sign_delta_q[i] *
                          (0.5 * time - t_1_sync_[i]) * std::pow(time, 3.0);
      } else if (time >= t_1_sync_[i] && time < t_2_sync_[i]) {
        (*delta_q_d)[i] = q_1_[i] + (time - t_1_sync_[i]) * dq_max_sync_[i] * sign_delta_q[i];
      } else if (time >= t_2_sync_[i] && time < t_f_sync_[i]) {
        (*delta_q_d)[i] =
            delta_q_[i] +
            0.5 *
                (1.0 / std::pow(delta_t_2_sync[i], 3.0) *
                     (time - t_1_sync_[i] - 2.0 * delta_t_2_sync[i] - t_d[i]) *
                     std::pow((time - t_1_sync_[i] - t_d[i]), 3.0) +
                 (2.0 * time - 2.0 * t_1_sync_[i] - delta_t_2_sync[i] - 2.0 * t_d[i])) *
                dq_max_sync_[i] * sign_delta_q[i];
      } else {
        (*delta_q_d)[i] = delta_q_[i];
        joint_motion_finished[i] = true;
      }
    }
  }
  return std::all_of(joint_motion_finished.cbegin(), joint_motion_finished.cend(),
                     [](bool is_finished) { return is_finished; });
}

void MotionGenerator::calculateSynchronizedValues() {
  Vector7d dq_max_reach(dq_max_);
  Vector7d t_f = Vector7d::Zero();
  Vector7d delta_t_2 = Vector7d::Zero();
  Vector7d t_1 = Vector7d::Zero();
  Vector7d delta_t_2_sync = Vector7d::Zero();
  Vector7i sign_delta_q;
  sign_delta_q << delta_q_.cwiseSign().cast<int>();

  for (Eigen::Index i = 0; i < 7U; i++) {
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished) {
      if (std::abs(delta_q_[i]) < (3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_start_[i]) +
                                   3.0 / 4.0 * (std::pow(dq_max_[i], 2.0) / ddq_max_goal_[i]))) {
        dq_max_reach[i] = std::sqrt(4.0 / 3.0 * delta_q_[i] * sign_delta_q[i] *
                                    (ddq_max_start_[i] * ddq_max_goal_[i]) /
                                    (ddq_max_start_[i] + ddq_max_goal_[i]));
      }
      t_1[i] = 1.5 * dq_max_reach[i] / ddq_max_start_[i];
      delta_t_2[i] = 1.5 * dq_max_reach[i] / ddq_max_goal_[i];
      t_f[i] = t_1[i] / 2.0 + delta_t_2[i] / 2.0 + std::abs(delta_q_[i]) / dq_max_reach[i];
    }
  }
  double max_t_f = t_f.maxCoeff();
  for (Eigen::Index i = 0; i < 7; i++) {
    if (std::abs(delta_q_[i]) > kDeltaQMotionFinished) {
      double a = 1.5 / 2.0 * (ddq_max_goal_[i] + ddq_max_start_[i]);            // NOLINT
      double b = -1.0 * max_t_f * ddq_max_goal_[i] * ddq_max_start_[i];         // NOLINT
      double c = std::abs(delta_q_[i]) * ddq_max_goal_[i] * ddq_max_start_[i];  // NOLINT
      double delta = b * b - 4.0 * a * c;
      if (delta < 0.0) {
        delta = 0.0;
      }
      dq_max_sync_[i] = (-1.0 * b - std::sqrt(delta)) / (2.0 * a);
      t_1_sync_[i] = 1.5 * dq_max_sync_[i] / ddq_max_start_[i];
      delta_t_2_sync[i] = 1.5 * dq_max_sync_[i] / ddq_max_goal_[i];
      t_f_sync_[i] =
          (t_1_sync_)[i] / 2.0 + delta_t_2_sync[i] / 2.0 + std::abs(delta_q_[i] / dq_max_sync_[i]);
      t_2_sync_[i] = (t_f_sync_)[i] - delta_t_2_sync[i];
      q_1_[i] = (dq_max_sync_)[i] * sign_delta_q[i] * (0.5 * (t_1_sync_)[i]);
    }
  }
}

franka::JointPositions MotionGenerator::operator()(const franka::RobotState& robot_state,
                                                   franka::Duration period) {
  time_ += period.toSec();

  if (time_ == 0.0) {
    q_start_ = Vector7d(robot_state.q.data());
    delta_q_ = q_goal_ - q_start_;
    calculateSynchronizedValues();
  }

  Vector7d delta_q_d;
  bool motion_finished = calculateDesiredValues(time_, &delta_q_d);

  std::array<double, 7> joint_positions;
  Eigen::VectorXd::Map(joint_positions.data(), 7) = (q_start_ + delta_q_d);
  franka::JointPositions output(joint_positions);
  output.motion_finished = motion_finished;
  return output;
}
