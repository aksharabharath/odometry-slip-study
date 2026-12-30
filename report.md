# Odometry Slip Study: Technical Report

This report explains a small Python simulation about wheel slip and encoder-only odometry. It compares the true pose of a differential-drive robot with the pose estimated from its wheel encoders when only the right drive wheel loses traction. The results come from the simulation in this repository. No hardware was tested.

## Question

**If the right drive wheel loses some traction, how far off does encoder-only odometry become from the robot's true pose?**

The simulation answers this by running the same fixed path at four right-wheel traction levels and measuring the difference between the true pose and the encoder-only estimate at every step.

## Robot and slip model

The robot moves on a flat 2D plane. The true robot and the encoder estimate both start at `(x, y) = (0, 0)` with heading `0`. The settings are in `src/robot_model.py`.

| Setting | Value |
| --- | --- |
| Wheel radius, `r` | 0.05 m |
| Wheelbase, `b` | 0.30 m |
| Time step, `dt` | 0.02 s |
| Straight distance | 2.0 m |
| Straight speed | 0.50 m/s |
| Steps per straight | 200 |
| Left turn angle | 90 degrees (`pi/2` rad) |
| Steps per turn | 24 |
| Path order | straight, left turn, straight, left turn |
| Right-wheel traction trials | 100%, 95%, 90%, 80% |

During a turn, the wheels spin in opposite directions at equal speeds. Their speed is chosen so an ideal turn reaches 90 degrees in 24 steps. Only the right-wheel traction changes between trials. The left wheel is always ideal, and the right-wheel traction stays constant during each trial.

### Robot motion update

For one step, let `d_L` and `d_R` be the signed distances the left and right wheels travel over the ground. The center distance and heading change are

```text
delta_s     = (d_L + d_R) / 2
delta_theta = (d_R - d_L) / b
```

If `|delta_theta| < 1e-12`, the step is treated as straight:

```text
x_new     = x + delta_s * cos(theta)
y_new     = y + delta_s * sin(theta)
theta_new = wrap(theta)
```

Otherwise, the step follows an exact circular arc:

```text
R             = delta_s / delta_theta
middle_angle  = theta + delta_theta / 2
chord         = 2 * R * sin(delta_theta / 2)
x_new         = x + chord * cos(middle_angle)
y_new         = y + chord * sin(middle_angle)
theta_new     = wrap(theta + delta_theta)
```

`wrap(angle)` keeps the heading between `-pi` and `pi`. The straight branch avoids dividing by zero when `delta_theta` is zero. A turn in place has `delta_s = 0`, so `R = 0` and the position stays put while the heading changes.

### Slip model

For a motion phase with commanded wheel speeds `v_L` and `v_R`, the wheel rotation rates are

```text
omega_L = v_L / r
omega_R = v_R / r
```

The encoders measure rotation over one time step:

```text
delta_phi_L = omega_L * dt
delta_phi_R = omega_R * dt
```

Encoder-only odometry converts those rotations back into wheel distances and assumes both wheels rolled without slipping:

```text
d_L_enc = r * delta_phi_L = v_L * dt
d_R_enc = r * delta_phi_R = v_R * dt
```

The ground-truth robot uses the ideal left wheel and a right wheel whose traction is `t`, where `0 <= t <= 1`:

```text
d_L_true = v_L * dt
d_R_true = t * v_R * dt
```

The matching right-wheel slip percentage is `100 * (1 - t)`, which gives 0%, 5%, 10%, and 20% slip for the four trials. Signs are kept during turns because the left wheel speed is negative and the right wheel speed is positive.

The true pose is updated with `d_L_true` and `d_R_true`. The encoder estimate is updated with `d_L_enc` and `d_R_enc`, so it never uses `t`. That means the encoder-only estimate is the same in every trial, while the true path changes with traction.

## Metric definitions

For each sample `k`, let the true pose be `(x_true, y_true, theta_true)` and the estimated pose be `(x_est, y_est, theta_est)`.

```text
position_error(k) = sqrt((x_true - x_est)^2 + (y_true - y_est)^2)
heading_error(k)  = abs(wrap(theta_true - theta_est))
```

- **Final position error (cm):** the position error at the last sample, multiplied by 100.
- **Max position error (cm):** the largest position error over all samples, multiplied by 100.
- **Final heading error (deg):** the absolute wrapped heading difference at the last sample, converted to degrees.
- **Max heading error (deg):** the largest absolute wrapped heading difference over all samples, converted to degrees.
- **Final position error (% of path):** `100 * final_position_error_m / total_true_path_length_m`.
- **True path length (m):** the sum over all steps of `abs((d_L_true + d_R_true) / 2)`, which is the distance the robot's center actually traveled.

Samples include the starting pose, where both errors are zero.

## Results

The table below copies `results/results.csv`:

| Traction (%) | Slip (%) | Final position error (cm) | Final heading error (deg) | Max position error (cm) | Max heading error (deg) | Final position error (% of path) | True path length (m) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 4.0 |
| 95.0 | 5.0 | 112.351 | 42.697 | 112.351 | 42.697 | 28.721 | 3.912 |
| 90.0 | 10.0 | 222.467 | 85.394 | 222.467 | 85.394 | 58.183 | 3.824 |
| 80.0 | 20.0 | 398.838 | 170.789 | 400.259 | 170.789 | 109.357 | 3.647 |

![Combined path comparison and error plots](results/plots.png)

The combined figure shows the four true paths and the single dashed encoder-only estimate on the left, and the final position and heading errors against right-wheel slip on the right. At 100% traction, the errors are 0.0 because the true robot and the estimate use the same wheel distances. At 5% slip, the final position error is already 112.351 cm with a 42.697 degree heading error. At 20% slip, the final position error is 398.838 cm and the final heading error is 170.789 degrees. The 20% trial has a maximum position error of 400.259 cm, slightly above its final error.

## Why the error builds up

The encoders count wheel rotation, not how far the wheel actually moves over the ground. When traction is below 100%, the right wheel rotates as commanded but pushes the robot forward less than the left wheel does. During a straight segment, this makes the true robot travel a shorter distance and curve to the right. The encoder estimate sees equal wheel rotations, so it drives straight at full speed. The small difference happens on every step and keeps adding up.

During a left turn, the left wheel is driven backward and the right wheel forward. Slip reduces the right wheel's forward ground travel while the left wheel keeps its full backward travel. As a result, the true turn is smaller than the planned 90 degrees, and the center moves backward instead of staying in place. The encoder estimate sees equal and opposite wheel rotations, so it turns the full 90 degrees in place. This leaves the true heading farther behind the estimate.

After the first turn, the true robot and the estimate point in different directions. The second straight then carries them farther apart because each one travels along its own heading. The second turn adds more heading error, and that heading error affects all later motion. The path is open-loop: the same wheel commands are used no matter where the robot thinks it is, so the errors do not get corrected. This is why the position error and heading error both grow as slip increases.

## Limitations

- This is a deterministic simulation. No physical robot or hardware was tested.
- Only the right wheel slips, the left wheel is always ideal, and traction stays constant during a trial.
- The slip model is a simple traction multiplier on right-wheel ground travel. It does not model tire deformation, lateral slip, load transfer, or motor delay.
- The encoders are perfect. There is no sensor noise, quantization, missed counts, or delay.
- The path is fixed and open-loop, with only four traction levels. The results describe this setup, not every robot or path.
- Motion is planar and 2D. Wheel radius, wheelbase, and other settings are exact and do not vary.

## Next tests

- Add encoder noise and quantization, then repeat each trial to compare random error with systematic slip error.
- Let traction change during a run, or test both wheels slipping on different surfaces.
- Try different paths, speeds, and longer runs to see how heading error feeds into position error.
- Add a heading sensor or a feedback controller that can correct the robot when slip occurs.
- Test finer traction steps and higher slip to see how the maximum position error behaves near large heading errors.
- Validate the model later on a small physical robot as a separate experiment.

## How to run the project

From the repository root, install the dependencies and run the experiment:

```bash
python3 -m pip install -r requirements.txt
python3 -m src.experiment
```

The command runs all four traction trials, prints a summary table, and saves `results/results.csv` plus the three figures in `results/`. To write the outputs somewhere else, use `python3 -m src.experiment --results-dir PATH`.
