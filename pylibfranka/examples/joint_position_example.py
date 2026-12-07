#!/usr/bin/env python3

# Copyright (c) 2025 Franka Robotics GmbH
# Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type examples)
# Use of this source code is governed by the Apache-2.0 license, see LICENSE

import argparse
import time

import numpy as np

from example_common import (
    MotionGenerator,
    add_robot_arguments,
    connect,
    get_profile,
    validate_joint_goal,
)

from pylibdiana import ControllerMode, JointPositions


def main():
    # Parse command line arguments
    parser = argparse.ArgumentParser()
    add_robot_arguments(parser)
    args = parser.parse_args()

    # Connect to robot
    robot = connect(args)
    profile = get_profile(args)

    try:
        # Set collision behavior
        lower_torque_thresholds = [20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0]
        upper_torque_thresholds = [20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0]
        lower_force_thresholds = [20.0, 20.0, 20.0, 25.0, 25.0, 25.0]
        upper_force_thresholds = [20.0, 20.0, 20.0, 25.0, 25.0, 25.0]

        robot.set_collision_behavior(
            lower_torque_thresholds,
            upper_torque_thresholds,
            lower_force_thresholds,
            upper_force_thresholds,
        )

        # First move the robot to a suitable joint configuration
        print("WARNING: This example will move the robot!")
        print("Please make sure to have the user stop button at hand!")
        input("Press Enter to continue...")

        # Move to the ready pose of the selected arm type
        q_goal = list(profile.q_ready)
        validate_joint_goal(q_goal)
        motion_generator = MotionGenerator(speed_factor=0.5, q_goal=q_goal)

        position_control = robot.start_joint_position_control(ControllerMode.JointImpedance)
        while True:
            state, duration = position_control.readOnce()
            joint_positions = motion_generator(state, duration.to_sec())
            position_control.writeOnce(joint_positions)
            if joint_positions.motion_finished:
                robot.stop()
                break

        print("Finished moving to initial joint configuration.")

        # Start joint position control with external control loop
        active_control = robot.start_joint_position_control(ControllerMode.CartesianImpedance)

        initial_position = [0.0] * 7
        time_elapsed = 0.0
        motion_finished = False

        # External control loop
        while not motion_finished:
            # Read robot state and duration
            robot_state, duration = active_control.readOnce()

            # Update time
            time_elapsed += duration.to_sec()

            # On first iteration, capture initial position
            if time_elapsed <= duration.to_sec():
                initial_position = robot_state.q_d if hasattr(robot_state, "q_d") else robot_state.q

            # Calculate delta angle using the same formula as in C++ example
            delta_angle = np.pi / 8.0 * (1 - np.cos(np.pi / 2.5 * time_elapsed))

            # Update joint positions
            new_positions = [
                initial_position[0],
                initial_position[1],
                initial_position[2],
                initial_position[3] + delta_angle * profile.joint_position_q4_scale,
                initial_position[4] + delta_angle * profile.joint_position_q5_scale,
                initial_position[5],
                initial_position[6] + delta_angle,
            ]

            # Set joint positions
            joint_positions = JointPositions(new_positions)

            # Set motion_finished flag to True on the last update
            if time_elapsed >= 5.0:
                joint_positions.motion_finished = True
                motion_finished = True
                print("Finished motion, shutting down example")

            # Send command to robot
            active_control.writeOnce(joint_positions)

    except Exception as e:
        print(f"Error occurred: {e}")
        if robot is not None:
            robot.stop()
        return -1


if __name__ == "__main__":
    main()
