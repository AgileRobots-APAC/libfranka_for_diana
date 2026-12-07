// Copyright (c) 2023 Franka Robotics GmbH
// Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type examples)
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <cmath>
#include <iostream>

#include <franka/active_control.h>
#include <franka/active_motion_generator.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include "examples_common.h"

/**
 * @example generate_cartesian_pose_motion_external_control_loop.cpp
 * An example showing how to generate a Cartesian motion with an external control loop.
 *
 * @warning Before executing this example, make sure there is enough space in front of the robot.
 */

int main(int argc, char** argv) {
  // Check whether the required arguments were passed
  ExampleArgs args;
  if (!parseExampleArgs(argc, argv, 0, "", &args)) {
    return -1;
  }

  try {
    franka::Robot robot(args.hostname, args.arm_type, args.realtime_config);
    setDefaultBehavior(robot, *args.profile);

    // First move the robot to a suitable joint configuration
    std::array<double, 7> q_goal = args.profile->q_ready;
    MotionGenerator motion_generator(0.5, q_goal);
    std::cout << "WARNING: This example will move the robot! "
              << "Please make sure to have the user stop button at hand!" << std::endl
              << "Press Enter to continue..." << std::endl;
    std::cin.ignore();
    robot.control(motion_generator);
    std::cout << "Finished moving to initial joint configuration." << std::endl;

    std::array<double, 16> initial_pose;
    double time = 0.0;

    auto callback_control = [&time, &initial_pose](
                                const franka::RobotState& robot_state,
                                franka::Duration period) -> franka::CartesianPose {
      time += period.toSec();

      if (time == 0.0) {
        initial_pose = robot_state.O_T_EE_c;
      }

      constexpr double kRadius = 0.3;
      double angle = M_PI / 4 * (1 - std::cos(M_PI / 5.0 * time));
      double delta_x = kRadius * std::sin(angle);
      double delta_z = kRadius * (std::cos(angle) - 1);

      std::array<double, 16> new_pose = initial_pose;
      new_pose[12] += delta_x;
      new_pose[14] += delta_z;

      if (time >= 10.0) {
        std::cout << std::endl << "Finished motion, shutting down example" << std::endl;
        return franka::MotionFinished(new_pose);
      }
      return new_pose;
    };

    bool motion_finished = false;
    auto active_control = robot.startCartesianPoseControl(
        research_interface::robot::Move::ControllerMode::kJointImpedance);
    while (!motion_finished) {
      auto read_once_return = active_control->readOnce();
      auto robot_state = read_once_return.first;
      auto duration = read_once_return.second;
      auto cartesian_positions = callback_control(robot_state, duration);
      motion_finished = cartesian_positions.motion_finished;
      active_control->writeOnce(cartesian_positions);
    }

  } catch (const franka::Exception& e) {
    std::cout << e.what() << std::endl;
    return -1;
  }

  return 0;
}
