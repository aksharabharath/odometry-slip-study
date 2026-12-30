"""Robot settings and pose types for the odometry slip study."""

import math
from dataclasses import dataclass


@dataclass
class RobotConfig:
    wheel_radius_m: float = 0.05
    wheelbase_m: float = 0.30
    dt_s: float = 0.02
    straight_distance_m: float = 2.0
    straight_speed_mps: float = 0.50
    turn_angle_rad: float = math.pi / 2
    turn_steps: int = 24

    def __post_init__(self):
        for name, value in vars(self).items():
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"{name} must be a positive number")


@dataclass
class Pose:
    x_m: float = 0.0
    y_m: float = 0.0
    heading_rad: float = 0.0


def wrap_angle(angle_rad):
    """Keep an angle between -pi and pi."""
    return (angle_rad + math.pi) % (2 * math.pi) - math.pi


def integrate_wheel_displacements(
    pose, left_wheel_distance_m, right_wheel_distance_m, wheelbase_m
):
    """Return the new pose after one differential-drive motion step."""
    if wheelbase_m <= 0:
        raise ValueError("wheelbase_m must be positive")

    ds = (left_wheel_distance_m + right_wheel_distance_m) / 2
    dtheta = (right_wheel_distance_m - left_wheel_distance_m) / wheelbase_m

    if abs(dtheta) < 1e-12:
        x_m = pose.x_m + ds * math.cos(pose.heading_rad)
        y_m = pose.y_m + ds * math.sin(pose.heading_rad)
    else:
        radius = ds / dtheta
        middle_heading = pose.heading_rad + dtheta / 2
        chord = 2 * radius * math.sin(dtheta / 2)
        x_m = pose.x_m + chord * math.cos(middle_heading)
        y_m = pose.y_m + chord * math.sin(middle_heading)

    return Pose(
        x_m=x_m,
        y_m=y_m,
        heading_rad=wrap_angle(pose.heading_rad + dtheta),
    )


@dataclass
class MotionPhase:
    """One part of the path, driven at constant left and right wheel speeds."""

    name: str
    left_speed_mps: float
    right_speed_mps: float
    steps: int
    dt_s: float


def ground_truth_step(pose, phase, config, right_wheel_traction):
    """Move one step using right-wheel traction and return (new pose, distance)."""
    if not 0 <= right_wheel_traction <= 1:
        raise ValueError("right_wheel_traction must be between 0 and 1")

    left_angular_speed = phase.left_speed_mps / config.wheel_radius_m
    right_angular_speed = phase.right_speed_mps / config.wheel_radius_m

    left_ground_travel = left_angular_speed * config.wheel_radius_m * phase.dt_s
    right_rotation_travel = right_angular_speed * config.wheel_radius_m * phase.dt_s
    right_ground_travel = right_rotation_travel * right_wheel_traction

    new_pose = integrate_wheel_displacements(
        pose, left_ground_travel, right_ground_travel, config.wheelbase_m
    )
    distance_moved = abs((left_ground_travel + right_ground_travel) / 2)

    return new_pose, distance_moved


def build_fixed_path(config=None):
    """Build the four-part path: straight, left turn, straight, left turn."""
    if config is None:
        config = RobotConfig()

    straight_steps = round(
        config.straight_distance_m / (config.straight_speed_mps * config.dt_s)
    )
    if not math.isclose(
        straight_steps * config.straight_speed_mps * config.dt_s,
        config.straight_distance_m,
    ):
        raise ValueError("straight_distance_m must fit a whole number of steps")

    # During a turn the wheels spin in opposite directions at the same speed.
    # This speed makes the turn add up to turn_angle_rad over turn_steps.
    turn_speed_mps = (
        config.turn_angle_rad
        * config.wheelbase_m
        / (2 * config.turn_steps * config.dt_s)
    )

    straight = MotionPhase(
        name="straight",
        left_speed_mps=config.straight_speed_mps,
        right_speed_mps=config.straight_speed_mps,
        steps=straight_steps,
        dt_s=config.dt_s,
    )
    left_turn = MotionPhase(
        name="left_turn",
        left_speed_mps=-turn_speed_mps,
        right_speed_mps=turn_speed_mps,
        steps=config.turn_steps,
        dt_s=config.dt_s,
    )

    return [straight, left_turn, straight, left_turn]
