# Odometry Slip Study

This repository is for a small Python simulation about wheel slip and odometry in a differential-drive robot.

My main question is: **If the right drive wheel loses some traction, how far off does encoder-only odometry become from the robot's true pose?**

Right now this repository only has the project plan. The simulation, results, and report have not been added yet.

## What I plan to build

- A simple differential-drive robot with a wheel radius, wheelbase, fixed timestep, and a true pose.
- A fixed path: drive straight for 2 m, turn left 90 degrees, drive straight for 2 m, and turn left 90 degrees again.
- Four trials where only the right-wheel traction changes: 100%, 95%, 90%, and 80%.
- Two paths for each trial: the real motion with slip and the pose estimated from encoder readings.
- A results table and plots showing position error, heading error, and the paths.

## Not part of this project

PID control, path planning, SLAM, computer vision, ROS, Gazebo, full physics, robot hardware, and random sensor noise are not included. This is a simulation only.
