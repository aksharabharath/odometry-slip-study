"""Run the four right-wheel traction trials for the odometry slip study."""

import math
from dataclasses import dataclass, field

from src.odometry import encoder_reading_for_step, integrate_encoder_odometry
from src.robot_model import (
    Pose,
    RobotConfig,
    build_fixed_path,
    ground_truth_step,
    wrap_angle,
)

# The right-wheel traction values to test, from no slip down to heavy slip.
TRACTION_LEVELS = (1.0, 0.95, 0.90, 0.80)


@dataclass
class TrialMetrics:
    """The summary error values for one traction trial."""

    traction_percent: float = 100.0
    slip_percent: float = 0.0
    final_position_error_cm: float = 0.0
    final_heading_error_deg: float = 0.0
    max_position_error_cm: float = 0.0
    max_heading_error_deg: float = 0.0
    final_position_error_percent_of_path: float = 0.0
    total_true_path_length_m: float = 0.0


@dataclass
class TrialResult:
    """The recorded values from one traction trial."""

    traction: float = 1.0
    times_s: list[float] = field(default_factory=list)
    true_poses: list[Pose] = field(default_factory=list)
    estimated_poses: list[Pose] = field(default_factory=list)
    position_errors_m: list[float] = field(default_factory=list)
    heading_errors_rad: list[float] = field(default_factory=list)
    total_true_distance_m: float = 0.0
    metrics: TrialMetrics = field(default_factory=TrialMetrics)


def position_error_m(true_pose, estimated_pose):
    """Return the distance between the true and estimated positions in metres."""
    return math.hypot(
        true_pose.x_m - estimated_pose.x_m,
        true_pose.y_m - estimated_pose.y_m,
    )


def heading_error_rad(true_pose, estimated_pose):
    """Return the absolute difference between the true and estimated headings."""
    return abs(wrap_angle(true_pose.heading_rad - estimated_pose.heading_rad))


def run_trial(right_wheel_traction, config=None):
    """Run the fixed path once with the given right-wheel traction."""
    if config is None:
        config = RobotConfig()

    path = build_fixed_path(config)
    result = TrialResult(traction=right_wheel_traction)

    # Both the real robot and the estimate start at the origin.
    true_pose = Pose()
    estimated_pose = Pose()
    time_s = 0.0
    total_true_distance_m = 0.0

    result.times_s.append(time_s)
    result.true_poses.append(true_pose)
    result.estimated_poses.append(estimated_pose)
    result.position_errors_m.append(0.0)
    result.heading_errors_rad.append(0.0)

    for phase in path:
        for _ in range(phase.steps):
            # The encoders only count wheel rotation. The reading is the same
            # for every trial because only the real ground travel changes.
            reading = encoder_reading_for_step(phase, config)

            true_pose, distance_moved = ground_truth_step(
                true_pose, phase, config, right_wheel_traction
            )
            estimated_pose = integrate_encoder_odometry(
                estimated_pose, reading, config
            )

            time_s += phase.dt_s
            total_true_distance_m += distance_moved

            result.times_s.append(time_s)
            result.true_poses.append(true_pose)
            result.estimated_poses.append(estimated_pose)
            result.position_errors_m.append(position_error_m(true_pose, estimated_pose))
            result.heading_errors_rad.append(heading_error_rad(true_pose, estimated_pose))

    result.total_true_distance_m = total_true_distance_m

    traction_percent = right_wheel_traction * 100.0
    final_position_error_m = result.position_errors_m[-1]
    if total_true_distance_m > 0:
        final_position_error_percent = (
            final_position_error_m / total_true_distance_m * 100.0
        )
    else:
        final_position_error_percent = 0.0

    result.metrics = TrialMetrics(
        traction_percent=traction_percent,
        slip_percent=100.0 - traction_percent,
        final_position_error_cm=final_position_error_m * 100.0,
        final_heading_error_deg=math.degrees(result.heading_errors_rad[-1]),
        max_position_error_cm=max(result.position_errors_m) * 100.0,
        max_heading_error_deg=math.degrees(max(result.heading_errors_rad)),
        final_position_error_percent_of_path=final_position_error_percent,
        total_true_path_length_m=total_true_distance_m,
    )
    return result
