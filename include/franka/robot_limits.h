// Copyright (c) 2023 Franka Robotics GmbH (limit structure derived from the former franka/rate_limiting.h)
// Copyright (c) 2026 Agile Robots SE
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#pragma once

#include <array>
#include <stdexcept>

#include <franka/rate_limiting.h>

/**
 * @file robot_limits.h
 * Contains the Diana robot models supported by libdiana and the per-model rate limits that
 * are used by the client-side rate limiter.
 */

namespace franka {

/**
 * Robot arm types supported by libdiana.
 *
 * The model is chosen at runtime when a Robot is constructed. Every Robot instance owns its own
 * RateLimits, so different arm types can be controlled from the same process. The arm type is
 * checked against the robot type reported by the connected robot when the Robot is constructed.
 */
enum class ArmType {
  kDiana3,
  kDiana7,
  kDiana7G2,
};

/**
 * Returns a human readable name of the given model.
 */
constexpr const char* toString(ArmType model) noexcept {
  switch (model) {
    case ArmType::kDiana3:
      return "diana3";
    case ArmType::kDiana7:
      return "diana7";
    case ArmType::kDiana7G2:
      return "diana7g2";
  }
  return "unknown";
}

/**
 * Rate limits of one robot model. All values already include the safety margin kLimitEps.
 */
struct RateLimits {
  /** Maximum torque rate */
  std::array<double, 7> max_torque_rate;
  /** Maximum joint jerk */
  std::array<double, 7> max_joint_jerk;
  /** Maximum joint acceleration */
  std::array<double, 7> max_joint_acceleration;
  /** Tolerance value for joint velocity limits (numerical errors and data losses) */
  std::array<double, 7> joint_velocity_limits_tolerance;
  /** Maximum translational jerk */
  double max_translational_jerk;
  /** Maximum translational acceleration */
  double max_translational_acceleration;
  /** Maximum translational velocity */
  double max_translational_velocity;
  /** Maximum rotational jerk */
  double max_rotational_jerk;
  /** Maximum rotational acceleration */
  double max_rotational_acceleration;
  /** Maximum rotational velocity */
  double max_rotational_velocity;
  /** Maximum elbow jerk */
  double max_elbow_jerk;
  /** Maximum elbow acceleration */
  double max_elbow_acceleration;
  /** Maximum elbow velocity */
  double max_elbow_velocity;
  /** Minimum elbow velocity */
  double min_elbow_velocity;
};

namespace detail {

constexpr std::array<double, 7> subtractEps(std::array<double, 7> values) {
  for (auto& value : values) {
    value -= kLimitEps;
  }
  return values;
}

/**
 * Builds RateLimits from the nominal (raw) limits of a robot model.
 * The safety margin kLimitEps is subtracted and the packet-loss tolerance is applied.
 */
constexpr RateLimits makeRateLimits(const std::array<double, 7>& torque_rate,
                                    const std::array<double, 7>& joint_jerk,
                                    const std::array<double, 7>& joint_acceleration,
                                    double translational_jerk,
                                    double translational_acceleration,
                                    double translational_velocity,
                                    double rotational_jerk,
                                    double rotational_acceleration,
                                    double rotational_velocity,
                                    double elbow_jerk,
                                    double elbow_acceleration,
                                    double elbow_velocity) {
  RateLimits limits{};
  limits.max_torque_rate = subtractEps(torque_rate);
  limits.max_joint_jerk = subtractEps(joint_jerk);
  limits.max_joint_acceleration = subtractEps(joint_acceleration);
  for (size_t i = 0; i < 7; ++i) {
    limits.joint_velocity_limits_tolerance[i] =
        kLimitEps + kTolNumberPacketsLost * kDeltaT * limits.max_joint_acceleration[i];
  }
  limits.max_translational_jerk = translational_jerk - kLimitEps;
  limits.max_translational_acceleration = translational_acceleration - kLimitEps;
  limits.max_translational_velocity =
      translational_velocity - kLimitEps -
      kTolNumberPacketsLost * kDeltaT * limits.max_translational_acceleration;
  limits.max_rotational_jerk = rotational_jerk - kLimitEps;
  limits.max_rotational_acceleration = rotational_acceleration - kLimitEps;
  limits.max_rotational_velocity =
      rotational_velocity - kLimitEps -
      kTolNumberPacketsLost * kDeltaT * limits.max_rotational_acceleration;
  limits.max_elbow_jerk = elbow_jerk - kLimitEps;
  limits.max_elbow_acceleration = elbow_acceleration - kLimitEps;
  limits.max_elbow_velocity =
      elbow_velocity - kLimitEps - kTolNumberPacketsLost * kDeltaT * limits.max_elbow_acceleration;
  limits.min_elbow_velocity = -limits.max_elbow_velocity;
  return limits;
}

}  // namespace detail

/**
 * Rate limits of the Diana3.
 */
inline constexpr RateLimits kDiana3RateLimits = detail::makeRateLimits(
    {5000, 3000, 3000, 2000, 2000, 2000, 2000},
    {4000.0, 4000.0, 4000.0, 4000.0, 5000.0, 5000.0, 5500.0},
    {7.853981634, 7.853981634, 7.853981634, 7.853981634, 9.424777961, 9.424777961, 11.519173062},
    2500,
    4.5,
    1.5,
    5000.0,
    9.424777961,
    3.14159265359,
    4000,
    7.853981634,
    2.6179938780);

/**
 * Rate limits of the Diana7.
 */
inline constexpr RateLimits kDiana7RateLimits =
    detail::makeRateLimits({5000, 3000, 3000, 2000, 2000, 2000, 2000},
                           {5000.0, 5000.0, 5500.0, 5500.0, 7000.0, 7000.0, 7000.0},
                           {9.424777961, 9.424777961, 10.995574288, 10.995574288, 14.137166941,
                            14.137166941, 14.137166941},
                           3000.0,
                           6.0,
                           2.0,
                           6500.0,
                           12.5663706144,
                           3.14159265359,
                           5500,
                           10.995574288,
                           3.6651914292);

/**
 * Rate limits of the Diana7G2.
 */
inline constexpr RateLimits kDiana7G2RateLimits =
    detail::makeRateLimits({5000, 3000, 3000, 2000, 2000, 2000, 2000},
                           {5000.0, 5000.0, 5500.0, 5500.0, 6500.0, 7000.0, 7000.0},
                           {9.424777961, 9.424777961, 10.995574288, 10.995574288, 12.566370614,
                            14.137166941, 14.137166941},
                           5000.0,
                           6.0,
                           2.0,
                           6500.0,
                           12.5663706144,
                           4.188790205,
                           6500,
                           10.995574288,
                           3.6651914292);

/**
 * Returns the rate limits of the given robot model.
 *
 * @throw std::invalid_argument if the model is unknown.
 */
constexpr const RateLimits& rateLimitsFor(ArmType model) {
  switch (model) {
    case ArmType::kDiana3:
      return kDiana3RateLimits;
    case ArmType::kDiana7:
      return kDiana7RateLimits;
    case ArmType::kDiana7G2:
      return kDiana7G2RateLimits;
  }
  throw std::invalid_argument("libdiana: unknown robot model");
}

}  // namespace franka
