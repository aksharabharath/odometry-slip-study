"""Run the four right-wheel traction trials for the odometry slip study."""

import argparse
import csv
import math
import os
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

# Keep Matplotlib's cache in a writable temporary folder.
os.environ.setdefault(
    "MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "odometry-slip-matplotlib-cache")
)
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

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

# Colors for the four true paths, in the same order as TRACTION_LEVELS.
TRUE_PATH_COLORS = ("tab:blue", "tab:orange", "tab:green", "tab:red")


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


def draw_trajectory_comparison(ax, results):
    """Draw the four true paths and the shared encoder-only estimate on an axis."""
    for result, color in zip(results, TRUE_PATH_COLORS):
        true_x = [pose.x_m for pose in result.true_poses]
        true_y = [pose.y_m for pose in result.true_poses]
        traction_percent = result.traction * 100.0
        ax.plot(
            true_x,
            true_y,
            color=color,
            linewidth=1.8,
            label=f"True path ({traction_percent:.0f}% traction)",
        )

    # The encoder readings do not depend on traction, so the estimate is the
    # same in every trial. Plot it once instead of four identical lines.
    estimated_poses = results[0].estimated_poses
    estimated_x = [pose.x_m for pose in estimated_poses]
    estimated_y = [pose.y_m for pose in estimated_poses]
    ax.plot(
        estimated_x,
        estimated_y,
        color="black",
        linestyle="--",
        linewidth=2.2,
        label="Encoder-only estimate (all trials)",
    )

    # Add a short label to each final endpoint. The 100% path and the estimate
    # finish at the same point, so their labels are offset in opposite directions.
    endpoint_offsets = ((14, 10), (12, 8), (12, -14), (10, -16))
    for result, color, offset in zip(results, TRUE_PATH_COLORS, endpoint_offsets):
        endpoint = result.true_poses[-1]
        traction_percent = result.traction * 100.0
        ax.annotate(
            f"End ({traction_percent:.0f}%)",
            xy=(endpoint.x_m, endpoint.y_m),
            xytext=offset,
            textcoords="offset points",
            color=color,
            fontsize=9,
            fontweight="bold",
            arrowprops=dict(arrowstyle="-", color=color, linewidth=0.8),
        )

    estimated_end = estimated_poses[-1]
    ax.annotate(
        "Estimate end",
        xy=(estimated_end.x_m, estimated_end.y_m),
        xytext=(14, -18),
        textcoords="offset points",
        color="black",
        fontsize=9,
        fontweight="bold",
        arrowprops=dict(arrowstyle="-", color="black", linewidth=0.8),
    )

    all_poses = [pose for result in results for pose in result.true_poses]
    all_poses.extend(estimated_poses)
    ax.set_xlim(-0.25, max(pose.x_m for pose in all_poses) + 0.8)
    ax.set_ylim(
        min(pose.y_m for pose in all_poses) - 0.45,
        max(pose.y_m for pose in all_poses) + 0.45,
    )
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("True and encoder-estimated robot paths")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=9)


# Colors for the two error curves in the error-vs-slip plot.
POSITION_ERROR_COLOR = "tab:blue"
HEADING_ERROR_COLOR = "tab:orange"


def draw_error_vs_slip(ax_position, results):
    """Draw final position and heading error against right-wheel slip on one axis.

    Position error (cm) uses the left y-axis and heading error (deg) uses a
    second y-axis on the right, so each curve keeps its own unit and color.
    """
    slip_percent = [result.metrics.slip_percent for result in results]
    position_error_cm = [result.metrics.final_position_error_cm for result in results]
    heading_error_deg = [result.metrics.final_heading_error_deg for result in results]

    (position_line,) = ax_position.plot(
        slip_percent,
        position_error_cm,
        color=POSITION_ERROR_COLOR,
        marker="o",
        markersize=7,
        linewidth=2.0,
        label="Final position error (cm, left axis)",
    )

    ax_position.set_xlabel("Right-wheel slip (%)")
    ax_position.set_ylabel("Final position error (cm)", color=POSITION_ERROR_COLOR)
    ax_position.tick_params(axis="y", colors=POSITION_ERROR_COLOR)
    ax_position.spines["left"].set_color(POSITION_ERROR_COLOR)
    ax_position.set_xlim(-1.5, max(slip_percent) + 2.5)
    # The headroom above each curve leaves room for the value labels.
    ax_position.set_ylim(0, 450)
    ax_position.set_title("Final odometry error vs right-wheel slip")
    ax_position.grid(True, alpha=0.3)

    # Heading error has its own scale on the right. The limits keep the two
    # curves apart so neither line hides the other.
    ax_heading = ax_position.twinx()
    (heading_line,) = ax_heading.plot(
        slip_percent,
        heading_error_deg,
        color=HEADING_ERROR_COLOR,
        marker="s",
        markersize=7,
        linewidth=2.0,
        label="Final heading error (deg, right axis)",
    )
    ax_heading.set_ylabel("Final heading error (deg)", color=HEADING_ERROR_COLOR)
    ax_heading.tick_params(axis="y", colors=HEADING_ERROR_COLOR)
    ax_heading.spines["right"].set_color(HEADING_ERROR_COLOR)
    ax_heading.set_ylim(0, 250)

    # Label each point with its value. The zero-slip trial sits at the origin
    # for both curves, so it needs no extra label.
    for slip, position_error in zip(slip_percent, position_error_cm):
        if position_error > 0:
            ax_position.annotate(
                f"{position_error:.1f}",
                xy=(slip, position_error),
                xytext=(0, 11),
                textcoords="offset points",
                ha="center",
                color=POSITION_ERROR_COLOR,
                fontsize=9,
            )
    for slip, heading_error in zip(slip_percent, heading_error_deg):
        if heading_error > 0:
            ax_heading.annotate(
                f"{heading_error:.1f}\N{DEGREE SIGN}",
                xy=(slip, heading_error),
                xytext=(0, -13),
                textcoords="offset points",
                ha="center",
                va="top",
                color=HEADING_ERROR_COLOR,
                fontsize=9,
            )

    ax_position.legend(
        handles=[position_line, heading_line],
        loc="upper left",
        fontsize=9,
    )


def plot_trajectory_comparison(results, output_path):
    """Save the figure with the four true paths and the shared estimate."""
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(figsize=(8, 7))
    draw_trajectory_comparison(ax, results)
    fig.tight_layout()
    fig.savefig(output_path, dpi=150)
    plt.close(fig)
    return output_path


def plot_error_vs_slip(results, output_path):
    """Save the figure with the final position and heading errors against slip."""
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    fig, ax_position = plt.subplots(figsize=(8, 6))
    draw_error_vs_slip(ax_position, results)
    fig.tight_layout()
    fig.savefig(output_path, dpi=150)
    plt.close(fig)
    return output_path


def plot_combined(results, output_path):
    """Save one combined figure with the path comparison and the error plots."""
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    fig, (ax_trajectory, ax_error) = plt.subplots(
        1, 2, figsize=(16, 7), gridspec_kw={"width_ratios": [1.05, 1]}
    )
    draw_trajectory_comparison(ax_trajectory, results)
    draw_error_vs_slip(ax_error, results)
    fig.suptitle("Odometry slip study: true paths and final errors", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(output_path, dpi=150)
    plt.close(fig)
    return output_path


def main(argv=None):
    """Run all four trials, save the CSV and three figures, and print a summary."""
    parser = argparse.ArgumentParser(
        description="Run the four right-wheel traction trials and save the results."
    )
    parser.add_argument(
        "--results-dir",
        type=Path,
        default=DEFAULT_RESULTS_DIR,
        help=(
            "Folder where results.csv and the figures are saved "
            "(default: the repo's results folder)."
        ),
    )
    args = parser.parse_args(argv)

    results = [run_trial(traction) for traction in TRACTION_LEVELS]
    csv_path = write_results_csv(results, args.results_dir / "results.csv")
    trajectory_path = plot_trajectory_comparison(
        results, args.results_dir / "trajectory_comparison.png"
    )
    error_plot_path = plot_error_vs_slip(
        results, args.results_dir / "error_vs_slip.png"
    )
    combined_path = plot_combined(results, args.results_dir / "plots.png")

    print("Odometry slip study summary")
    print_summary_table(results)
    print()
    print(f"Saved results to {csv_path}")
    print(f"Saved trajectory comparison plot to {trajectory_path}")
    print(f"Saved error vs slip plot to {error_plot_path}")
    print(f"Saved combined plots figure to {combined_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
