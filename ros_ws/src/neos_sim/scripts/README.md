# Localization evaluation: ground truth vs EKF odometry vs SLAM

These scripts measure how far the robot's pose estimates are from where it really is, to show that SLAM localization corrects the drift that odometry alone accumulates.

| Source | Where it comes from | What it shows |
|---|---|---|
| Ground truth | `/sim/ground_truth`: Gazebo's OdometryPublisher system (`neos_desc/urdf/gazebo_plugin.urdf.xacro.xml`), read straight from physics | Where the robot really is. Sim only |
| EKF odometry | `/odometry/filtered` | Wheel odometry + IMU. No external reference, so error grows the further you drive |
| SLAM localization | TF `map -> base_link` | EKF corrected by lidar scan matching against the map |

## Running a drive

Restart the sim before every drive, so the EKF's `odom` frame and ground truth start together.

```bash
# Terminal 1
ros2 launch neos_sim sim.launch.py
# Terminal 2: SLAM. Mapping (map:=true) or localization on a saved map (map:=false)
ros2 launch neos_slam slam_toolbox.launch.py map:=false
# Terminal 3: start logging BEFORE driving
ros2 run neos_sim pose_logger.py --ros-args -p use_sim_time:=true -p run:=drive1
# Terminal 4
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Drive, then Ctrl-C the logger. The log is in `/workspace/eval/drive1.csv` (gitignored). The logger refuses to overwrite an existing run unless you pass `-p overwrite:=true`.

A good drive for this is long (50 m or more), has lots of turns (heading error is what makes odometry drift fastest), and ends back where it started.

If the logger keeps warning that there is no `map -> base_link` TF, SLAM isn't running, or it isn't on sim time. `sim.launch.py` only sets `use_sim_time` for the nodes it starts itself.

## Plotting

```bash
ros2 run neos_sim plot_runs.py /workspace/eval/drive1.csv /workspace/eval/drive2.csv /workspace/eval/drive3.csv
```

The script only needs numpy and matplotlib, so `python3 plot_runs.py ...` also works on the host. It writes these files to `/workspace/eval/plots/`:
- `<run>.png`: the path overlay, plus position error and heading error vs distance travelled.
- `summary.png`: every drive's error curves together.
- `summary.csv`: RMSE, max and final error per drive and method. The same table is printed to the terminal.

Each estimate is moved so that its first sample sits exactly on ground truth's first sample. The `odom` and `map` frames start wherever the robot was, so this lines them up with the world frame. It removes only the starting offset, not drift. Error is plotted against distance travelled because odometry drift grows with distance driven, not with time.

## Caveat

In the sim, odometry only drifts because `sim_odometry_noise` adds error, so the EKF curve's size is set by the constants in `src/sim_odometry_noise.cpp`. Base those constants on real hardware, or repeat the drives at a few noise levels, so the result doesn't depend on numbers you picked.
