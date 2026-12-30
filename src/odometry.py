"""Encoder readings and encoder-only odometry for the odometry slip study."""

from dataclasses import dataclass

from src.robot_model import integrate_wheel_displacements


@dataclass
class EncoderReading:
    """How far the left and right wheels rotated during one timestep, in radians."""

    left_rotation_rad: float = 0.0
    right_rotation_rad: float = 0.0


def encoder_reading_for_step(phase, config):
    """Return the ideal encoder increments for one timestep of a motion phase."""
    left_rotation_rad = phase.left_speed_mps / config.wheel_radius_m * phase.dt_s
    right_rotation_rad = phase.right_speed_mps / config.wheel_radius_m * phase.dt_s
    return EncoderReading(
        left_rotation_rad=left_rotation_rad,
        right_rotation_rad=right_rotation_rad,
    )


def integrate_encoder_odometry(pose, reading, config):
    """Estimate the next pose from encoder readings, assuming the wheels do not slip."""
    left_wheel_distance_m = reading.left_rotation_rad * config.wheel_radius_m
    right_wheel_distance_m = reading.right_rotation_rad * config.wheel_radius_m
    return integrate_wheel_displacements(
        pose, left_wheel_distance_m, right_wheel_distance_m, config.wheelbase_m
    )
