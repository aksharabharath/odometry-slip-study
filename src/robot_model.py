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
