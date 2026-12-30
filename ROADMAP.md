# Project Plan

I split this project into 15 small commits. Each commit has one main job so I can test it and explain what changed. Starting with step 05, each commit also adds one small piece to `README.md`.

| # | Commit message | Main files | Status |
| ---: | --- | --- | --- |
| 01 | Set up the repository and project plan | `README.md`, `ROADMAP.md`, `.gitignore` | Done |
| 02 | Add project dependencies and source folder | `requirements.txt`, `src/__init__.py` | Done |
| 03 | Add robot settings and pose class | `src/robot_model.py` | Done |
| 04 | Add differential-drive motion calculation | `src/robot_model.py` | Done |
| 05 | Add the straight-and-turn path | `src/robot_model.py`, `README.md` | Not started |
| 06 | Add the right-wheel slip model | `src/robot_model.py`, `README.md` | Not started |
| 07 | Add encoder-only odometry | `src/odometry.py`, `README.md` | Not started |
| 08 | Run all four traction trials | `src/experiment.py`, `README.md` | Not started |
| 09 | Calculate pose errors | `src/experiment.py`, `README.md` | Not started |
| 10 | Save results to CSV | `results/results.csv`, `README.md` | Not started |
| 11 | Plot true and estimated paths | `results/trajectory_comparison.png`, `README.md` | Not started |
| 12 | Add error plots | `results/error_vs_slip.png`, `results/plots.png`, `README.md` | Not started |
| 13 | Finish the project README | `README.md` | Not started |
| 14 | Write the project report | `report.md`, `README.md` | Not started |
| 15 | Run final checks | all files | Not started |

## Experiment reminders

- Add one short, natural README update after each step so the finished README is built little by little.
- Use a wheel radius of 0.05 m, a wheelbase of 0.30 m, and a timestep of 0.02 s.
- Keep the left wheel ideal. On the right wheel, only the fraction set by traction becomes real ground travel.
- The encoders report wheel rotation, not ground travel. Odometry uses those readings and assumes no slip.
- Only right-wheel traction changes between trials.
- Report final position error in centimeters, final heading error in degrees, and the maximum values of both.

## Not part of this project

No PID controller, path planner, SLAM, computer vision, ROS, Gazebo, full physics engine, hardware testing, or random-noise experiment.
