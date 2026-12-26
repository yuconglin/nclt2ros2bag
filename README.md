# nclt2ros2bag

Convert an [NCLT](http://robots.engin.umich.edu/nclt/) session (CSV + `velodyne_sync/*.bin`) into a ROS 2
sqlite3 bag that `lightning-lm` can read.

## Requirements

- ROS 2 Jazzy (or Humble) sourced, providing `rclpy`, `rosbag2_py`, `sensor_msgs`; plus `numpy`.
- A session downloaded from the NCLT site with this layout (only the starred files are read):

```
2013-01-10/
├── velodyne_sync/*.bin      *   one file per scan, file name = utime in microseconds
├── ms25.csv                 *   IMU: utime, mag(3), accel(3), gyro(3)
├── gps_rtk.csv              *   optional (skip with --no-gps)
└── groundtruth_2013-01-10.csv   only needed for evaluation
```

## Usage

```bash
source /opt/ros/jazzy/setup.bash          # needs rclpy, rosbag2_py, numpy
python3 nclt2ros2bag.py ~/data/nclt/2013-01-10 ~/data/NCLT/20130110
```

The output directory must not exist. It will contain `20130110_0.db3`, `metadata.yaml` and a symlink
`20130110.db3`, so both of these work:

```bash
ros2 run lightning run_slam_offline --input_bag ~/data/NCLT/20130110/20130110.db3 --config ./config/default_nclt.yaml
ros2 run lightning run_slam_offline --input_bag ~/data/NCLT/20130110 --config ./config/default_nclt.yaml
```

Options: `--no-gps`, `--max-scans N` (quick tests), `--start-offset S`, `--lidar-time-offset S`,
`--imu-rotation NAME` / `--imu-matrix r00,...,r22` (use `--imu-matrix=...` when the first number is negative).

## Topics

| Topic | Type | Source |
|---|---|---|
| `points_raw` | `sensor_msgs/PointCloud2` (`x y z intensity time ring`, frame `velodyne`) | `velodyne_sync/*.bin`, stamp = file name |
| `imu_raw` | `sensor_msgs/Imu` (frame `velodyne`) | `ms25.csv` accel + gyro |
| `gps_rtk_fix` | `sensor_msgs/NavSatFix` | `gps_rtk.csv` (not used by SLAM) |

Decisions worth knowing:

- Point `time` is 0 for all points (NCLT sync scans have none); lightning then derives it from yaw and `ring`
  (the laser id), which matches the data (clockwise, about one revolution per scan).
- The IMU is written unrotated (`identity`). This was chosen against `groundtruth_2013-01-10.csv`: the 24
  axis-aligned IMU rotations scored very differently, and identity was best over the full run.

## Status

Full 2013-01-10 session (5120 scans) through `run_slam_offline` with `config/default_nclt.yaml`
(UI off): ~1 min, 973 keyframes. Against `groundtruth_2013-01-10.csv` (3D, SE(3)-aligned):

| | RMSE | max |
|---|---|---|
| `traj_lio.txt` | 1.90 m | 7.04 m |
| `traj_opt.txt` (loop closure) | 1.55 m | 3.34 m |

On the first 200 s, identity gives 0.18 m RMSE versus 15-20 m for the worst rotations; `diag(-1,1,-1)` (the physically
motivated first guess) gave ~80 m over the full run. A +-0.2 s scan-stamp shift (`--lidar-time-offset`) made no clear
difference. RTK is a poor reference for this session; use the ground-truth file.

## Evaluating a run

`run_slam_offline --output_dir <dir>` writes `traj_lio.txt` and `traj_opt.txt` (TUM format). Interpolate the
ground-truth positions (columns 2-4 of `groundtruth_*.csv`, `utime` in microseconds) at the trajectory
timestamps, align with a rigid (Umeyama) fit and compute the RMSE; that is how the numbers above were obtained.
