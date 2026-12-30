"""Run the four right-wheel traction trials for the odometry slip study."""

import argparse
import csv
import math
from dataclasses import dataclass, field
from pathlib import Path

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


# The columns written to results.csv, in the same order every time.
CSV_COLUMNS = (
    "traction_percent",
    "slip_percent",
    "final_position_error_cm",
    "final_heading_error_deg",
    "max_position_error_cm",
    "max_heading_error_deg",
    "final_position_error_percent_of_path",
    "total_true_path_length_m",
)

# The summary values are rounded to this many decimal places in the CSV so the
# file stays easy to read. Three places is plenty for centimeters and degrees.
CSV_DECIMAL_PLACES = 3

# The repo's results folder, found from this file so it works from any folder.
DEFAULT_RESULTS_DIR = Path(__file__).resolve().parent.parent / "results"


def write_results_csv(results, output_path):
    """Write one row of summary values per trial to a CSV file."""
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    with output_path.open("w", newline="") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(CSV_COLUMNS)
        for result in results:
            metrics = result.metrics
            writer.writerow(
                round(getattr(metrics, column), CSV_DECIMAL_PLACES)
                for column in CSV_COLUMNS
            )

    return output_path


def print_summary_table(results):
    """Print the main error values for each trial as a simple text table."""
    headers = (
        "Traction (%)",
        "Slip (%)",
        "Final pos error (cm)",
        "Max pos error (cm)",
        "Final heading error (deg)",
        "Max heading error (deg)",
    )

    rows = []
    for result in results:
        metrics = result.metrics
        rows.append(
            (
                f"{metrics.traction_percent:.0f}",
                f"{metrics.slip_percent:.0f}",
                f"{metrics.final_position_error_cm:.2f}",
                f"{metrics.max_position_error_cm:.2f}",
                f"{metrics.final_heading_error_deg:.2f}",
                f"{metrics.max_heading_error_deg:.2f}",
            )
        )

    widths = [len(header) for header in headers]
    for row in rows:
        for index, cell in enumerate(row):
            widths[index] = max(widths[index], len(cell))

    def format_row(cells):
        return "  ".join(cell.rjust(width) for cell, width in zip(cells, widths))

    print(format_row(headers))
    print("  ".join("-" * width for width in widths))
    for row in rows:
        print(format_row(row))


def main(argv=None):
    """Run all four trials, save the results CSV, and print a summary table."""
    parser = argparse.ArgumentParser(
        description="Run the four right-wheel traction trials and save a results CSV."
    )
    parser.add_argument(
        "--results-dir",
        type=Path,
        default=DEFAULT_RESULTS_DIR,
        help="Folder where results.csv is saved (default: the repo's results folder).",
    )
    args = parser.parse_args(argv)

    results = [run_trial(traction) for traction in TRACTION_LEVELS]
    csv_path = write_results_csv(results, args.results_dir / "results.csv")

    print("Odometry slip study summary")
    print_summary_table(results)
    print()
    print(f"Saved results to {csv_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
