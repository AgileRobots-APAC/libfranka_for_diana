// Copyright (c) 2023 Franka Robotics GmbH
// Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type examples)
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <cmath>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

/**
 * @example generate_elbow_motion.cpp
 * An example showing how to move the robot's elbow.
 *
 * @warning Before executing this example, make sure that the elbow has enough space to move.
 */

int main(int argc, char** argv) {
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
    std::array<double, 2> initial_elbow;
    double time = 0.0;
    robot.control([&time, &initial_pose, &initial_elbow, profile = args.profile](
                      const franka::RobotState& robot_state,
                      franka::Duration period) -> franka::CartesianPose {
      time += period.toSec();

      if (time == 0.0) {
        initial_pose = robot_state.O_T_EE;
        initial_elbow = robot_state.elbow;
      }

      double angle = profile->elbow_amplitude * (1.0 - std::cos(M_PI / 5.0 * time));

      auto elbow = initial_elbow;
      elbow[0] += angle;

      if (time >= 10.0) {
        std::cout << std::endl << "Finished motion, shutting down example" << std::endl;
        return franka::MotionFinished({initial_pose, elbow});
      }

      return {initial_pose, elbow};
    });
  } catch (const franka::Exception& e) {
    std::cout << e.what() << std::endl;
    return -1;
  }

  return 0;
}
