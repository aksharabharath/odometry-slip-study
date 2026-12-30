# Odometry Slip Study

This repository is for a small Python simulation about wheel slip and odometry in a differential-drive robot. It is a simple simulation only. I did not build or drive a real robot for this project.

My main question is: **If the right drive wheel loses some traction, how far off does encoder-only odometry become from the robot's true pose?**

The short answer is: a lot, even when the slip is small. With 5% slip on the right wheel, the encoder-only estimate ends up 112.351 cm away from the true position and 42.697 degrees off in heading. With 20% slip, the final position error is 398.838 cm and the heading error is 170.789 degrees, so odometry thinks the robot is facing almost the opposite way from where it really is. Those numbers come straight from the simulation and are saved in `results/results.csv`.

I split the project into 15 small steps. The plan and the status of each step are in [ROADMAP.md](ROADMAP.md).

The project is complete now. I ran the final checks and they all passed: `python3 -m src.experiment` rebuilds `results/results.csv` and all three figures, and the numbers in this README and in [report.md](report.md) match the CSV.

## The robot and the fixed setup

| Setting | Value |
| --- | --- |
| Wheel radius | 0.05 m |
| Wheelbase (distance between the two wheels) | 0.30 m |
| Timestep | 0.02 s |
| Straight distance | 2 m |
| Straight speed | 0.50 m/s |
| Turn angle | 90 degrees to the left |
| Steps per turn | 24 |
| Start pose | (0, 0) m, heading 0 degrees (along +x) |
| Total steps | 448 (8.96 s) |

The path is fixed: drive straight for 2 m, turn left 90 degrees, drive straight for 2 m, and turn left 90 degrees again. Each straight takes 200 steps at 0.50 m/s. Each turn takes 24 steps, with the wheels spinning in opposite directions at the same speed so the robot turns on the spot.

With no slip, the robot drives from (0, 0) to (2, 0), turns left to face +y, drives to (2, 2), and turns left again to face -x. The center of the robot travels 4.0 m in total.

## How the robot is modeled

The settings and the `Pose` class are in `src/robot_model.py`. A pose is just an x position, a y position, and a heading in radians.

`integrate_wheel_displacements(...)` in the same file updates the pose for one step from the distance each wheel actually rolled on the ground. It uses the exact circular arc instead of a small-angle shortcut. The center of the robot moves `ds = (left + right) / 2` and the heading changes by `dtheta = (right - left) / wheelbase`. When `dtheta` is basically zero the robot drives in a straight line. When the robot turns on the spot the position stays the same and only the heading changes. Straight driving and turning in place both work without dividing by zero.

## How right-wheel slip is modeled

`ground_truth_step(...)` in `src/robot_model.py` moves the real robot one step and returns the new pose.

- The left wheel is ideal. It always moves the distance it rotates.
- The right wheel still rotates the same way, but only the fraction set by traction becomes real ground travel. The rest is lost to slip.

So the right wheel's ground travel is its rotation distance multiplied by traction. Traction of 1.0 (100%) means no slip. Traction of 0.90 means the right wheel keeps 90% of its push and loses 10%. Because the left wheel keeps full grip while the right wheel pushes less, the robot curves to the right during a straight and turns less than 90 degrees in a turn. In a turn the center of the robot also slides a little backward instead of staying in one spot, because the left wheel pushes backward harder than the right wheel pushes forward.

## How the encoders and odometry work

`encoder_reading_for_step(...)` and `integrate_encoder_odometry(...)` in `src/odometry.py` produce the estimate.

The encoders measure how far each wheel rotated, not how far it actually traveled on the ground. The wheels are commanded to spin at the same speeds in every trial, so the encoder readings are the same in every trial too. Odometry takes those readings, multiplies by the wheel radius, and assumes neither wheel slipped. That means the encoder-only estimate is exactly the same in all four trials. It is the ideal path with no slip, and it ends at (2.000, 2.000) m facing -x (180 degrees, which the code stores as -180 degrees).

## What changed between trials

Only one thing changes from trial to trial: the right-wheel traction. The four trials use traction of 100%, 95%, 90%, and 80%, which is the same as slip of 0%, 5%, 10%, and 20%.

Everything else stays the same: the fixed path, the speed commands, the start pose, the timestep, the encoder readings, and the odometry calculation. There is no random noise, so running the code again gives exactly the same numbers.

## How the error is measured

`TrialMetrics` in `src/experiment.py` records the error summary for each trial.

- **Final position error (cm):** the straight-line distance between the true pose and the estimated pose at the end.
- **Maximum position error (cm):** the largest distance between them at any step.
- **Final heading error (deg):** the absolute difference between the true and estimated headings at the end, wrapped to between -180 and 180 degrees.
- **Maximum heading error (deg):** the largest heading difference at any step.
- **Final position error as a percent of the true path length:** the final position error divided by the distance the robot's center actually traveled.
- **True path length (m):** how far the robot's center really traveled. It is less than 4.0 m once the right wheel slips.

## How to run it

From the repository folder, run:

```
python3 -m src.experiment
```

It runs all four trials, prints a short summary table, and saves `results/results.csv` and the three figures in `results/`. It needs Python 3 and the packages listed in `requirements.txt` (numpy and matplotlib).

## Results

Running `python3 -m src.experiment` runs all four traction trials and saves this table to `results/results.csv`:

| Traction (%) | Slip (%) | Final position error (cm) | Final heading error (deg) | Max position error (cm) | Max heading error (deg) | Final position error (% of path) | True path length (m) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 4.0 |
| 95.0 | 5.0 | 112.351 | 42.697 | 112.351 | 42.697 | 28.721 | 3.912 |
| 90.0 | 10.0 | 222.467 | 85.394 | 222.467 | 85.394 | 58.183 | 3.824 |
| 80.0 | 20.0 | 398.838 | 170.789 | 400.259 | 170.789 | 109.357 | 3.647 |

Each row is one trial, and the columns give the right-wheel traction and the matching slip, the final and maximum position errors in centimeters and heading errors in degrees, the final position error as a percentage of the true center path length, and how far the robot's center actually traveled.

## What actually happened

With 100% traction nothing goes wrong. The real robot and the estimate are at the same pose at every step, every error is 0.0, and the true path is 4.0 m long. The two lines sit right on top of each other in the plot.

As soon as the right wheel slips, the estimate and the real robot start to separate. Take the 95% trial. During the first straight the robot curves to the right. By the end of that straight it is at (1.914, -0.322) m facing -19.1 degrees, while odometry still has it at (2.000, 0.000) m facing 0 degrees. The position error is already 33.33 cm and the heading error is 19.1 degrees. The other trials show the same thing, only bigger: after the first straight the robot is 38.2 degrees to the right of the estimate at 90% traction and 76.39 degrees to the right at 80% traction, with a position error of 65.49 cm and 124.06 cm.

The turns make it worse too. A left turn is supposed to rotate the robot 90 degrees. In this model the right wheel only pushes forward with its reduced traction while the left wheel rolls backward at full speed, so the robot only turns (1 + traction) / 2 of the commanded angle. That is 87.75 degrees at 95% traction, 85.5 degrees at 90%, and 81 degrees at 80%, while the estimate turns the full 90 degrees every time.

The robot is also driven open-loop. It gets the same wheel commands no matter where odometry thinks it is, so nothing ever steers it back toward the planned path.

The second straight is where most of the error shows up. The robot starts it already pointing to the right of where odometry thinks it is, and then it curves right again. The two paths split faster and faster. After the second straight at 80% traction the position error is 400.259 cm, which is the largest value in the whole study.

Here is where the robot really ends up in each trial. The encoder-only estimate always ends at (2.000, 2.000) m facing -x.

| Traction (%) | True end position (m) | True final heading (deg) | Final position error (cm) | Final heading error (deg) |
| ---: | --- | ---: | ---: | ---: |
| 100.0 | (2.000, 2.000) | 180.00 | 0.0 | 0.0 |
| 95.0 | (2.906, 1.336) | 137.30 | 112.351 | 42.697 |
| 90.0 | (3.389, 0.262) | 94.61 | 222.467 | 85.394 |
| 80.0 | (2.667, -1.932) | 9.21 | 398.838 | 170.789 |

A few things stand out from the numbers:

- **The heading error grows in step with the slip.** It is 42.697 degrees at 5% slip, 85.394 degrees at 10%, and 170.789 degrees at 20%. That is about 8.54 degrees of final heading error for every 1% of slip. Each straight adds about 3.82 degrees per 1% of slip because the robot curves while the estimate goes straight, and each turn adds 0.45 degrees per 1% of slip because the robot turns less than commanded. With two straights and two turns that adds up to 8.54 degrees per 1% of slip.
- **The position error grows almost as fast as the slip.** Going from 5% to 10% slip almost doubles the final position error, from 112.351 cm to 222.467 cm. Going from 10% to 20% slip takes it to 398.838 cm, which is a bit less than double.
- **The true path gets shorter as slip goes up.** It drops from 4.0 m at 100% traction to 3.912 m, 3.824 m, and 3.647 m. The slipping right wheel pushes the robot less far on every step.
- **The worst trial ends up more than 100% off.** At 80% traction the final position error is 398.838 cm, which is larger than the 3.647 m the robot actually traveled. The estimate ends up farther from the robot than the robot traveled in total.
- **In the 80% trial the error peaks just before the end.** The maximum position error is 400.259 cm at step 424 (t = 8.48 s), the end of the second straight. It dips a little to 398.838 cm during the last turn. In the other trials the maximum position error is the same as the final position error, so the gap was still growing at the end.

## Figures

The combined figure has the path comparison on the left and the final error plot on the right:

![Combined figure with the path comparison and the error plots](results/plots.png)

The two halves are also saved as separate images.

![True and encoder-estimated paths for the four traction trials](results/trajectory_comparison.png)

The figure shows the single dashed encoder-only estimate against the four true paths as right-wheel traction drops from 100% to 80%.

![Final position error in centimeters and final heading error in degrees against right-wheel slip](results/error_vs_slip.png)

The blue curve shows the final position error on the left axis, in centimeters, and the orange curve shows the final heading error on the right axis, in degrees. Both grow as the right wheel slips more.

## Limitations

- **This is a simple simulation, not a hardware test.** No real robot was built or driven, and no real wheel was measured. The results only show what this model predicts.
- **The slip is a fixed fraction.** In every trial the right wheel keeps the same fraction of its rotation on every step, whether the robot is going straight or turning. A real slipping wheel would depend on the surface, the load, the speed, and whether the robot is turning, and it would change from step to step.
- **Only the right wheel slips.** The left wheel is always perfect.
- **The encoders are perfect.** They report the exact rotation of each wheel, with no noise, no rounding, and no missed counts. Real encoders would add some error of their own.
- **There is no other sensor.** No gyroscope, IMU, camera, or GPS is used, so nothing ever corrects the estimate and the error only grows.
- **Everything is deterministic.** There is no randomness, so the same run gives the same numbers every time.
- **The path is short.** It has 448 steps (8.96 s), two straights, and two turns. A longer path or a different shape would give different numbers.
- **Only four traction levels are tested:** 100%, 95%, 90%, and 80%.
- **Heading error is wrapped to between -180 and 180 degrees.** The largest heading error here is 170.789 degrees, so none of these results are cut off by the wrap. With more slip, a wrapped heading error could make the drift look smaller than it really is.

## Next tests

- Add random noise to the encoder readings and see how much extra error it causes on top of the slip.
- Add a gyroscope or IMU that measures how fast the robot is turning, and fuse it with the wheel odometry to see if it fixes the heading error.
- Make the slip depend on speed or on turning, or let it change randomly from step to step, instead of using one fixed fraction.
- Test left-wheel slip, and test both wheels slipping by the same amount. My guess is that with both wheels slipping equally the robot would still drive straight but fall short, with almost no heading error.
- Try more traction levels, like 85%, 70%, or 50%, and a longer path with more turns, to see how the error grows.
- Try a curved path, or drive the same path backward, to see if the direction changes the size of the error.
- Build a small real robot with wheel encoders and run the same path on a smooth floor and on a slippery surface, then compare the real error with the simulation.

## Repository layout

```
odometry-slip-study/
├── README.md
├── ROADMAP.md
├── report.md
├── requirements.txt
├── results/
│   ├── error_vs_slip.png
│   ├── plots.png
│   ├── results.csv
│   └── trajectory_comparison.png
└── src/
    ├── __init__.py
    ├── experiment.py
    ├── odometry.py
    └── robot_model.py
```

- `src/robot_model.py`: robot settings, `Pose`, the one-step motion calculation, the fixed path, and the right-wheel slip model.
- `src/odometry.py`: encoder readings and the encoder-only odometry estimate.
- `src/experiment.py`: runs the four trials, calculates the errors, writes the CSV, and draws the figures.
- `report.md`: the longer written report about the project.
- `results/results.csv`: the summary table, one row per trial.
- `results/trajectory_comparison.png`, `results/error_vs_slip.png`, `results/plots.png`: the figures.
- `ROADMAP.md`: the 15 steps I used to build the project and which ones are done.
- `requirements.txt`: the Python packages the project needs (numpy and matplotlib).
- `README.md`: this file.

## Project report

There is a longer write-up of the whole project in [report.md](report.md).

## Not part of this project

PID control, path planning, SLAM, computer vision, ROS, Gazebo, full physics, robot hardware, and random sensor noise are not included. This is a simulation only.
