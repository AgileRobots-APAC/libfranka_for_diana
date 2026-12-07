// Copyright (c) 2023 Franka Robotics GmbH
// Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type examples)
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <cmath>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

/**
 * @example joint_point_to_point_motion.cpp
 * An example that moves the robot to a target position by commanding joint positions.
 *
 * @warning Before executing this example, make sure there is enough space in front of the robot.
 */

int main(int argc, char** argv) {
  ExampleArgs args;
  if (!parseExampleArgs(argc, argv, 8,
                        "<joint0> <joint1> <joint2> <joint3> <joint4> <joint5> <joint6> "
                        "<speed-factor>\n"
                        "joint0 to joint6 are joint angles in [rad].\n"
                        "speed-factor must be between zero and one.",
                        &args)) {
    return -1;
  }
  try {
    franka::Robot robot(args.hostname, args.arm_type, args.realtime_config);
    setDefaultBehavior(robot, *args.profile);

    std::array<double, 7> q_goal;
    for (size_t i = 0; i < 7; i++) {
      q_goal[i] = std::stod(argv[i + 3]);
    }
    double speed_factor = std::stod(argv[10]);

    // Refuse Franka style goals: the joint 4 direction of Diana arms is opposite.
    validateJointGoal(q_goal);

    // Set additional parameters always before the control loop, NEVER in the control loop!
    // Set collision behavior.
    const double last_force = args.profile->point_to_point_last_force_threshold;
    robot.setCollisionBehavior(
        {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}}, {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
        {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}}, {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
        {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}}, {{20.0, 20.0, 20.0, 20.0, 20.0, last_force}},
        {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}}, {{10.0, 10.0, 10.0, 10.0, 10.0, last_force}});

    MotionGenerator motion_generator(speed_factor, q_goal);
    std::cout << "WARNING: This example will move the robot! "
              << "Please make sure to have the user stop button at hand!" << std::endl
              << "Press Enter to continue..." << std::endl;
    std::cin.ignore();
    robot.control(motion_generator);
    std::cout << "Motion finished" << std::endl;
  } catch (const franka::Exception& e) {
    std::cout << e.what() << std::endl;
    return -1;
  }

  return 0;
}
