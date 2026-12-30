# Odometry Slip Study

This repository is for a small Python simulation about wheel slip and odometry in a differential-drive robot.

My main question is: **If the right drive wheel loses some traction, how far off does encoder-only odometry become from the robot's true pose?**

I am building the project one small step at a time, and this README will grow with each step.

The full write-up of the question, model, results, limitations, and next tests is in [report.md](report.md).

## What is built so far

- The robot settings and `Pose` class are in `src/robot_model.py`.
- `integrate_wheel_displacements(...)` updates the pose for one step using the exact circular arc for the left and right wheel distances.
- Straight driving and turning in place both work without dividing by zero.

`build_fixed_path(...)` in `src/robot_model.py` now sets up the whole path: drive straight for 2 m, turn left 90 degrees, drive straight for 2 m, and turn left 90 degrees again. The robot uses a wheel radius of 0.05 m, a wheelbase of 0.30 m, and 0.02 s steps, so each straight takes 200 steps at 0.50 m/s and each turn takes 24 steps.

`ground_truth_step(...)` in `src/robot_model.py` now moves the robot one step with right-wheel slip. The left wheel stays ideal, and the right wheel's ground travel is its rotation distance multiplied by traction.

`encoder_reading_for_step(...)` and `integrate_encoder_odometry(...)` in `src/odometry.py` now estimate the pose from encoder readings. The encoders measure wheel rotation, not ground travel, so odometry assumes there is no slip and the estimate does not use traction.

`run_trial(...)` in `src/experiment.py` now runs the fixed path for four right-wheel traction trials: 100%, 95%, 90%, and 80%. Each trial compares the real path, where the right wheel slips, with the same encoder-only estimate, which assumes no slip.

`TrialMetrics` in `src/experiment.py` now records the error summary for each trial. Final position error is the straight-line distance between the true and estimated poses at the end, in centimeters, while maximum position error is the largest distance at any step. Final heading error is the absolute wrapped heading difference at the end, in degrees, while maximum heading error is the largest heading difference at any step. Final position error as a percent of the true center path length compares the final position error with the distance the robot's center actually traveled.

## Results

Running `python3 -m src.experiment` runs all four traction trials and saves this table to `results/results.csv`:

| Traction (%) | Slip (%) | Final position error (cm) | Final heading error (deg) | Max position error (cm) | Max heading error (deg) | Final position error (% of path) | True path length (m) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 4.0 |
| 95.0 | 5.0 | 112.351 | 42.697 | 112.351 | 42.697 | 28.721 | 3.912 |
| 90.0 | 10.0 | 222.467 | 85.394 | 222.467 | 85.394 | 58.183 | 3.824 |
| 80.0 | 20.0 | 398.838 | 170.789 | 400.259 | 170.789 | 109.357 | 3.647 |

Each row is one trial, and the columns give the right-wheel traction and the matching slip, the final and maximum position errors in centimeters and heading errors in degrees, the final position error as a percentage of the true center path length, and how far the robot's center actually traveled.

![True and encoder-estimated paths for the four traction trials](results/trajectory_comparison.png)

The figure shows the single dashed encoder-only estimate against the four true paths as right-wheel traction drops from 100% to 80%.

The final errors from the table are also plotted against right-wheel slip:

![Final position error in centimeters and final heading error in degrees against right-wheel slip](results/error_vs_slip.png)

The blue curve shows the final position error on the left axis, in centimeters, and the orange curve shows the final heading error on the right axis, in degrees. Both grow as the right wheel slips more.

![Combined figure with the path comparison and the error plots](results/plots.png)

The combined figure puts the path comparison and the error plot side by side.

## What is still to come

- A fixed path: drive straight for 2 m, turn left 90 degrees, drive straight for 2 m, and turn left 90 degrees again.
- Four trials where only the right-wheel traction changes: 100%, 95%, 90%, and 80%.
- Two paths for each trial: the real motion with slip and the pose estimated from encoder readings.
- A results table and plots showing position error, heading error, and the paths.

## Not part of this project

PID control, path planning, SLAM, computer vision, ROS, Gazebo, full physics, robot hardware, and random sensor noise are not included. This is a simulation only.
