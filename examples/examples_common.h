// Copyright (c) 2023 Franka Robotics GmbH
// Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type example profiles)
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#pragma once

#include <array>
#include <string>

#include <Eigen/Core>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/robot.h>
#include <franka/robot_limits.h>
#include <franka/robot_state.h>

/**
 * @file examples_common.h
 * Contains common types and functions for the examples.
 */

/**
 * Arm specific parameters used by the examples.
 *
 * Diana arms do NOT share the joint conventions of the Franka robots: e.g. the direction of joint 4
 * is opposite, so the Franka start poses (q4 = -3 * pi / 4) must never be sent to a Diana. All
 * pose, sign and gain values used by the examples live here and nowhere else. Joint 6 of the Diana7
 * additionally points to the opposite direction than on the Diana3 / Diana7G2.
 */
struct ArmProfile {
  franka::ArmType arm_type;
  /// Command line name of the arm, e.g. "diana7".
  const char* name;
  /// Start pose used by most examples.
  std::array<double, 7> q_ready;
  /// Start pose of the motion_with_control example (joint 4 at pi / 2).
  std::array<double, 7> q_ready_motion_with_control;
  /// Default joint impedance (Nm/rad).
  std::array<double, 7> joint_impedance;
  /// Default Cartesian impedance (N/m and Nm/rad).
  std::array<double, 6> cartesian_impedance;
  /// Stiffness / damping of the joint impedance controller example.
  std::array<double, 7> k_gains;
  std::array<double, 7> d_gains;
  /// Gains of the force controller example.
  double force_k_p;
  double force_k_i;
  /// Amplitude of the elbow motion example in rad.
  double elbow_amplitude;
  /// Per-joint direction/scale of the joint velocity examples (multiplied with omega).
  std::array<double, 7> joint_velocity_direction;
  /// Scale of the joint 4 / joint 5 offsets in the joint position examples.
  double joint_position_q4_scale;
  double joint_position_q5_scale;
  double joint_position_external_loop_q4_scale;
  double joint_position_external_loop_q5_scale;
  /// Stiffness of the cartesian_impedance_control example (N/m and Nm/rad); the damping is derived
  /// from it with a damping ratio of 1.
  double cartesian_translational_stiffness;
  double cartesian_rotational_stiffness;
  /// Upper limit of the force collision threshold of the last Cartesian axis used by the
  /// joint_point_to_point_motion example.
  double point_to_point_last_force_threshold;
};

/**
 * Returns the profile of the given arm type.
 */
const ArmProfile& armProfile(franka::ArmType arm_type);

/**
 * Parsed standard command line arguments of the examples: `<arm-type> <robot-hostname> ...`.
 * The arm type is mandatory so that an example can never run with the wrong arm's parameters.
 */
struct ExampleArgs {
  franka::ArmType arm_type;
  const ArmProfile* profile;
  std::string hostname;
  /// Real-time is enforced by default; `--ignore-realtime` on the command line switches it off.
  franka::RealtimeConfig realtime_config = franka::RealtimeConfig::kEnforce;
};

/**
 * Parses `<arm-type> <robot-hostname>` from argv[1] and argv[2]. The optional flag
 * `--ignore-realtime` may appear anywhere; it is removed from argv (so the examples can keep
 * indexing their own arguments after the hostname) and sets `args->realtime_config` to kIgnore.
 *
 * @param[in] argc Argument count of main.
 * @param[in,out] argv Arguments of main (`--ignore-realtime` is removed).
 * @param[in] extra_arguments Number of additional arguments expected after the hostname.
 * @param[in] extra_usage Usage text of the additional arguments (may be empty).
 * @param[out] args Parsed arguments.
 *
 * @return true on success; otherwise a usage message was printed and false is returned.
 */
bool parseExampleArgs(int argc,
                      char** argv,
                      int extra_arguments,
                      const std::string& extra_usage,
                      ExampleArgs* args);

/**
 * Throws std::invalid_argument if the joint goal is not plausible for a Diana arm. Franka goals
 * have a negative joint 4, which is the opposite direction on a Diana.
 */
void validateJointGoal(const std::array<double, 7>& q_goal);

/**
 * Sets a default collision behavior, joint impedance and Cartesian impedance.
 *
 * @param[in] robot Robot instance to set behavior on.
 * @param[in] profile Profile of the arm type that robot was created with.
 */
void setDefaultBehavior(franka::Robot& robot, const ArmProfile& profile);

/**
 * An example showing how to generate a joint pose motion to a goal position. Adapted from:
 * Wisama Khalil and Etienne Dombre. 2002. Modeling, Identification and Control of Robots
 * (Kogan Page Science Paper edition).
 */
class MotionGenerator {
 public:
  /**
   * Creates a new MotionGenerator instance for a target q.
   *
   * @param[in] speed_factor General speed factor in range [0, 1].
   * @param[in] q_goal Target joint positions.
   */
  MotionGenerator(double speed_factor, const std::array<double, 7>& q_goal);

  /**
   * Sends joint position calculations
   *
   * @param[in] robot_state Current state of the robot.
   * @param[in] period Duration of execution.
   *
   * @return Joint positions for use inside a control loop.
   */
  franka::JointPositions operator()(const franka::RobotState& robot_state, franka::Duration period);

 private:
  using Vector7d = Eigen::Matrix<double, 7, 1, Eigen::ColMajor>;
  using Vector7i = Eigen::Matrix<int, 7, 1, Eigen::ColMajor>;

  bool calculateDesiredValues(double time, Vector7d* delta_q_d) const;
  void calculateSynchronizedValues();

  static constexpr double kDeltaQMotionFinished = 1e-6;
  Vector7d q_goal_;

  Vector7d q_start_;
  Vector7d delta_q_;

  Vector7d dq_max_sync_;
  Vector7d t_1_sync_;
  Vector7d t_2_sync_;
  Vector7d t_f_sync_;
  Vector7d q_1_;

  double time_ = 0.0;

  Vector7d dq_max_ = (Vector7d() << 2.0, 2.0, 2.0, 2.0, 2.5, 2.5, 2.5).finished();
  Vector7d ddq_max_start_ = (Vector7d() << 1, 1, 1, 1, 1, 1, 1).finished();
  Vector7d ddq_max_goal_ = (Vector7d() << 1, 1, 1, 1, 1, 1, 1).finished();
};
