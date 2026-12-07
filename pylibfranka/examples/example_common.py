# Copyright (c) 2026 Agile Robots SE (modifications: per-arm-type example profiles)
import argparse
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from pylibdiana import ArmType, JointPositions, RealtimeConfig, Robot, RobotState


@dataclass(frozen=True)
class ArmProfile:
    """Arm specific parameters of the examples.

    Diana arms do NOT share the joint conventions of Franka robots: the direction of joint 4 is
    opposite (Franka ready pose has q4 = -3*pi/4), so Franka poses must never be sent to a Diana.
    Joint 6 of the Diana7 additionally points in the opposite direction than on Diana3/Diana7G2.
    """

    arm_type: ArmType
    q_ready: Tuple[float, ...]
    joint_impedance: Tuple[float, ...]
    cartesian_impedance: Tuple[float, ...]
    # Per-joint direction/scale of the joint velocity example (multiplied with omega).
    joint_velocity_direction: Tuple[float, ...]
    # Sign of joint 6 in hand-written poses (-1 on the Diana7).
    joint6_sign: float
    # Scale of the joint 4 / joint 5 offsets in the joint position example (negative: the joint
    # moves towards smaller angles; joint 4 of the Diana3 goes towards its 0 deg limit, away from
    # the 175 deg limit).
    joint_position_q4_scale: float
    joint_position_q5_scale: float


ARM_PROFILES = {
    "diana3": ArmProfile(
        ArmType.kDiana3,
        (0.0, -np.pi / 4, 0.0, 3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4),
        (600.0, 600.0, 400.0, 100.0, 100.0, 100.0, 100.0),
        (600.0, 600.0, 600.0, 200.0, 200.0, 200.0),
        (0.0, 0.0, 0.0, -1.0, 1.0, 1.0, 1.0),
        1.0,
        -0.5,
        1.0,
    ),
    "diana7": ArmProfile(
        ArmType.kDiana7,
        (0.0, -np.pi / 4, 0.0, 3 * np.pi / 4, 0.0, -np.pi / 2, np.pi / 4),
        (2000.0, 2000.0, 2000.0, 1000.0, 700.0, 700.0, 700.0),
        (6000.0, 6000.0, 6000.0, 1000.0, 1000.0, 1000.0),
        (0.0, 0.0, 0.0, -0.5, 1.0, 1.0, 1.0),
        -1.0,
        -0.5,
        0.5,
    ),
    "diana7g2": ArmProfile(
        ArmType.kDiana7G2,
        (0.0, -np.pi / 4, 0.0, 3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4),
        (2000.0, 2000.0, 2000.0, 1000.0, 700.0, 700.0, 700.0),
        (6000.0, 6000.0, 6000.0, 1000.0, 1000.0, 1000.0),
        (0.0, 0.0, 0.0, -0.5, 1.0, 1.0, 1.0),
        1.0,
        -0.5,
        0.5,
    ),
}

# Guard against Franka style poses sneaking into a profile.
for _name, _profile in ARM_PROFILES.items():
    assert _profile.q_ready[3] > 0, f"{_name}: Diana joint 4 direction is opposite to Franka"


def add_robot_arguments(parser: argparse.ArgumentParser):
    """Adds the --ip and the mandatory --arm arguments."""
    parser.add_argument("--ip", type=str, default="localhost", help="Robot IP address")
    parser.add_argument(
        "--arm",
        type=str,
        required=True,
        choices=sorted(ARM_PROFILES),
        help="Arm type of the robot (selects limits and example parameters)",
    )
    parser.add_argument(
        "--ignore-realtime",
        action="store_true",
        help="Do not require a real-time kernel (real-time is enforced by default)",
    )


def get_profile(args) -> ArmProfile:
    return ARM_PROFILES[args.arm]


def connect(args) -> Robot:
    """Connects to the robot using the arm type given on the command line.

    Real-time is enforced unless --ignore-realtime was given.
    """
    realtime_config = RealtimeConfig.kIgnore if args.ignore_realtime else RealtimeConfig.kEnforce
    return Robot(args.ip, get_profile(args).arm_type, realtime_config)


def validate_joint_goal(q_goal: List[float]):
    """Refuses Franka style goals (negative joint 4)."""
    if q_goal[3] < 0:
        raise ValueError(
            "Joint 4 goal is negative. The joint 4 direction of Diana arms is opposite to "
            "Franka robots; refusing to move to a Franka style pose."
        )


def setDefaultBehaviour(robot: Robot, profile: ArmProfile):
    # Set collision behavior
    lower_torque_thresholds = [20.0] * 7  # Nm
    upper_torque_thresholds = [40.0] * 7  # Nm
    lower_force_thresholds = [10.0] * 6  # N (linear) and Nm (angular)
    upper_force_thresholds = [20.0] * 6  # N (linear) and Nm (angular)

    robot.set_collision_behavior(
        lower_torque_thresholds,
        upper_torque_thresholds,
        lower_force_thresholds,
        upper_force_thresholds,
    )

    # Set joint impedance
    robot.set_joint_impedance(list(profile.joint_impedance))  # Nm/rad
    robot.set_cartesian_impedance(list(profile.cartesian_impedance))  # N/m and Nm/rad


class MotionGenerator:
    def __init__(self, speed_factor: float, q_goal: List[float]):
        self.q_goal = np.array(q_goal)
        self.time = 0.0

        # Constants from C++ implementation
        self.dq_max = np.array([2.0, 2.0, 2.0, 2.0, 2.5, 2.5, 2.5]) * speed_factor
        self.ddq_max_start = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]) * speed_factor
        self.ddq_max_goal = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]) * speed_factor

        # Initialize variables
        self.q_start = np.zeros(7)
        self.delta_q = np.zeros(7)
        self.dq_max_sync = np.zeros(7)
        self.t_1_sync = np.zeros(7)
        self.t_2_sync = np.zeros(7)
        self.t_f_sync = np.zeros(7)
        self.q_1 = np.zeros(7)

        self.delta_q_motion_finished = 1e-12
        self.initialized = False

    def calculate_synchronized_values(self):
        dq_max_reach = self.dq_max.copy()
        t_f = np.zeros(7)
        delta_t_2 = np.zeros(7)
        t_1 = np.zeros(7)
        delta_t_2_sync = np.zeros(7)
        sign_delta_q = np.sign(self.delta_q).astype(int)

        for i in range(7):
            if abs(self.delta_q[i]) > self.delta_q_motion_finished:
                # Calculate maximum reachable velocity
                if abs(self.delta_q[i]) < (
                    3.0 / 4.0 * (self.dq_max[i] ** 2 / self.ddq_max_start[i])
                    + 3.0 / 4.0 * (self.dq_max[i] ** 2 / self.ddq_max_goal[i])
                ):
                    dq_max_reach[i] = np.sqrt(
                        4.0
                        / 3.0
                        * self.delta_q[i]
                        * sign_delta_q[i]
                        * (self.ddq_max_start[i] * self.ddq_max_goal[i])
                        / (self.ddq_max_start[i] + self.ddq_max_goal[i])
                    )

                t_1[i] = 1.5 * dq_max_reach[i] / self.ddq_max_start[i]
                delta_t_2[i] = 1.5 * dq_max_reach[i] / self.ddq_max_goal[i]
                t_f[i] = t_1[i] / 2.0 + delta_t_2[i] / 2.0 + abs(self.delta_q[i]) / dq_max_reach[i]

        max_t_f = np.max(t_f)

        for i in range(7):
            if abs(self.delta_q[i]) > self.delta_q_motion_finished:
                a = 1.5 / 2.0 * (self.ddq_max_goal[i] + self.ddq_max_start[i])
                b = -1.0 * max_t_f * self.ddq_max_goal[i] * self.ddq_max_start[i]
                c = abs(self.delta_q[i]) * self.ddq_max_goal[i] * self.ddq_max_start[i]

                delta = b * b - 4.0 * a * c
                if delta < 0.0:
                    delta = 0.0

                self.dq_max_sync[i] = (-1.0 * b - np.sqrt(delta)) / (2.0 * a)
                self.t_1_sync[i] = 1.5 * self.dq_max_sync[i] / self.ddq_max_start[i]
                delta_t_2_sync[i] = 1.5 * self.dq_max_sync[i] / self.ddq_max_goal[i]
                self.t_f_sync[i] = (
                    self.t_1_sync[i] / 2.0
                    + delta_t_2_sync[i] / 2.0
                    + abs(self.delta_q[i] / self.dq_max_sync[i])
                )
                self.t_2_sync[i] = self.t_f_sync[i] - delta_t_2_sync[i]
                self.q_1[i] = self.dq_max_sync[i] * sign_delta_q[i] * (0.5 * self.t_1_sync[i])

    def calculate_desired_values(self, t: float) -> Tuple[np.ndarray, bool]:
        delta_q_d = np.zeros(7)
        sign_delta_q = np.sign(self.delta_q).astype(int)
        t_d = self.t_2_sync - self.t_1_sync
        delta_t_2_sync = self.t_f_sync - self.t_2_sync
        joint_motion_finished = [False] * 7

        for i in range(7):
            if abs(self.delta_q[i]) < self.delta_q_motion_finished:
                delta_q_d[i] = 0
                joint_motion_finished[i] = True
            else:
                if t < self.t_1_sync[i]:
                    delta_q_d[i] = (
                        -1.0
                        / (self.t_1_sync[i] ** 3)
                        * self.dq_max_sync[i]
                        * sign_delta_q[i]
                        * (0.5 * t - self.t_1_sync[i])
                        * (t**3)
                    )
                elif t >= self.t_1_sync[i] and t < self.t_2_sync[i]:
                    delta_q_d[i] = (
                        self.q_1[i] + (t - self.t_1_sync[i]) * self.dq_max_sync[i] * sign_delta_q[i]
                    )
                elif t >= self.t_2_sync[i] and t < self.t_f_sync[i]:
                    delta_q_d[i] = (
                        self.delta_q[i]
                        + 0.5
                        * (
                            1.0
                            / (delta_t_2_sync[i] ** 3)
                            * (t - self.t_1_sync[i] - 2.0 * delta_t_2_sync[i] - t_d[i])
                            * ((t - self.t_1_sync[i] - t_d[i]) ** 3)
                            + (2.0 * t - 2.0 * self.t_1_sync[i] - delta_t_2_sync[i] - 2.0 * t_d[i])
                        )
                        * self.dq_max_sync[i]
                        * sign_delta_q[i]
                    )
                else:
                    # Hold the final value, but only declare finished if close enough
                    delta_q_d[i] = self.delta_q[i]
                    joint_motion_finished[i] = True

        return delta_q_d, all(joint_motion_finished)

    def __call__(self, robot_state: RobotState, duration_sec: float) -> JointPositions:
        self.time += duration_sec

        if not self.initialized:
            self.q_start = np.array(robot_state.q)
            self.delta_q = self.q_goal - self.q_start
            self.calculate_synchronized_values()
            self.initialized = True

        delta_q_d, motion_finished = self.calculate_desired_values(self.time)
        joint_positions = list(self.q_start + delta_q_d)

        output = JointPositions(joint_positions)
        output.motion_finished = motion_finished
        return output
