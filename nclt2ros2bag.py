#!/usr/bin/env python3
"""Convert one NCLT session (CSV + velodyne_sync/*.bin) into a ROS 2 sqlite3 bag.

Topics written (matching lightning-lm's config/default_nclt.yaml):
  points_raw   sensor_msgs/PointCloud2  x y z intensity time ring  (frame: velodyne)
  imu_raw      sensor_msgs/Imu          from ms25.csv (accel + gyro)
  gps_rtk_fix  sensor_msgs/NavSatFix    from gps_rtk.csv (optional, unused by SLAM)

Run with ROS 2 sourced:  source /opt/ros/jazzy/setup.bash
"""
import argparse
import heapq
import shutil
import struct
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus, PointCloud2, PointField

# velodyne_sync record: x,y,z uint16 (0.005 m, offset -100 m), intensity uint8, laser id uint8
VEL_DTYPE = np.dtype([("x", "<u2"), ("y", "<u2"), ("z", "<u2"), ("i", "u1"), ("l", "u1")])
# output point layout (point_step 24, offsets match PCL's velodyne_ros::Point by name)
OUT_DTYPE = np.dtype(
    {
        "names": ["x", "y", "z", "intensity", "time", "ring"],
        "formats": ["<f4", "<f4", "<f4", "<f4", "<f4", "<u2"],
        "offsets": [0, 4, 8, 12, 16, 20],
        "itemsize": 24,
    }
)
FIELDS = [
    PointField(name=n, offset=o, datatype=t, count=1)
    for n, o, t in [
        ("x", 0, PointField.FLOAT32),
        ("y", 4, PointField.FLOAT32),
        ("z", 8, PointField.FLOAT32),
        ("intensity", 12, PointField.FLOAT32),
        ("time", 16, PointField.FLOAT32),
        ("ring", 20, PointField.UINT16),
    ]
]

# Rotation applied to the MS25 accel/gyro before writing imu_raw.  The default (identity) was chosen by
# evaluating against groundtruth_*.csv; see README.md.
IMU_ROTATIONS = {
    "diag(-1,1,-1)": np.diag([-1.0, 1.0, -1.0]),
    "diag(1,-1,-1)": np.diag([1.0, -1.0, -1.0]),
    "swap_xy_flip_z": np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]]),
    "swap_xy_neg_flip_z": np.array([[0.0, -1, 0], [-1, 0, 0], [0, 0, -1]]),
    "identity": np.eye(3),
}


def stamp(utime: int) -> Time:
    return Time(sec=int(utime // 1_000_000), nanosec=int(utime % 1_000_000) * 1000)


def read_velodyne(path: Path, frame_id: str, utime: int, time_offset_us: int = 0) -> bytes:
    raw = np.fromfile(path, dtype=VEL_DTYPE)
    out = np.zeros(raw.shape[0], dtype=OUT_DTYPE)
    out["x"] = raw["x"] * 0.005 - 100.0
    out["y"] = raw["y"] * 0.005 - 100.0
    out["z"] = raw["z"] * 0.005 - 100.0
    out["intensity"] = raw["i"]
    out["ring"] = raw["l"]
    # NCLT sync scans carry no per-point time; 0 makes lightning derive it from yaw + ring.
    msg = PointCloud2()
    msg.header.stamp = stamp(utime + time_offset_us)
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = out.shape[0]
    msg.fields = FIELDS
    msg.is_bigendian = False
    msg.point_step = OUT_DTYPE.itemsize
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = False
    msg.data = out.tobytes()
    return serialize_message(msg)


def imu_messages(csv: Path, R: np.ndarray, frame_id: str):
    d = np.loadtxt(csv, delimiter=",")
    for row in d:
        acc = R @ row[4:7]
        gyr = R @ row[7:10]
        m = Imu()
        m.header.stamp = stamp(int(row[0]))
        m.header.frame_id = frame_id
        m.orientation_covariance[0] = -1.0  # orientation not provided
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, acc)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, gyr)
        yield int(row[0]), serialize_message(m)


def gps_messages(csv: Path):
    d = np.genfromtxt(csv, delimiter=",")
    for row in d:
        m = NavSatFix()
        m.header.stamp = stamp(int(row[0]))
        m.header.frame_id = "gps_rtk"
        m.status.status = NavSatStatus.STATUS_FIX if row[1] >= 3 else NavSatStatus.STATUS_NO_FIX
        m.status.service = NavSatStatus.SERVICE_GPS
        m.latitude = float(np.degrees(row[3]))
        m.longitude = float(np.degrees(row[4]))
        m.altitude = float(row[5])
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        yield int(row[0]), serialize_message(m)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", type=Path, help="NCLT session dir, e.g. ~/data/nclt/2013-01-10")
    ap.add_argument("output", type=Path, help="output bag directory (must not exist), e.g. ~/data/NCLT/20130110")
    ap.add_argument("--imu-rotation", choices=list(IMU_ROTATIONS), default="identity")
    ap.add_argument("--imu-matrix", help="9 comma-separated numbers (row-major 3x3), overrides --imu-rotation")
    ap.add_argument("--lidar-time-offset", type=float, default=0.0,
                    help="seconds added to every scan stamp (use -0.1 if the file stamp is the scan END)")
    ap.add_argument("--no-gps", action="store_true", help="skip gps_rtk_fix")
    ap.add_argument("--max-scans", type=int, default=0, help="only convert the first N scans (testing)")
    ap.add_argument("--start-offset", type=float, default=0.0,
                    help="skip data earlier than this many seconds after the first scan")
    args = ap.parse_args()

    session, out = args.session.expanduser(), args.output.expanduser()
    if out.exists():
        sys.exit(f"{out} already exists; refusing to overwrite")
    scans = sorted((session / "velodyne_sync").glob("*.bin"), key=lambda p: int(p.stem))
    if not scans:
        sys.exit(f"no scans in {session}/velodyne_sync")
    t0 = int(scans[0].stem) + int(args.start_offset * 1e6)
    scans = [p for p in scans if int(p.stem) >= t0]
    if args.max_scans:
        scans = scans[: args.max_scans]
    t_end = int(scans[-1].stem)

    # Bag layout: <output>/<name>_0.db3 + metadata.yaml  (a directory bag)
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(out), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    for tid, (name, typ) in enumerate([("points_raw", "sensor_msgs/msg/PointCloud2"), ("imu_raw", "sensor_msgs/msg/Imu"),
                      ("gps_rtk_fix", "sensor_msgs/msg/NavSatFix")]):
        if name == "gps_rtk_fix" and args.no_gps:
            continue
        writer.create_topic(rosbag2_py.TopicMetadata(id=tid, name=name, type=typ, serialization_format="cdr"))

    off_us = int(round(args.lidar_time_offset * 1e6))

    def scan_stream():
        for p in scans:
            ut = int(p.stem)
            yield ut + off_us, read_velodyne(p, "velodyne", ut, off_us)

    def bounded(it):
        return ((t, b) for t, b in it if t0 <= t <= t_end)

    R = (np.array([float(v) for v in args.imu_matrix.split(",")]).reshape(3, 3)
         if args.imu_matrix else IMU_ROTATIONS[args.imu_rotation])
    streams = [
        (("points_raw"), scan_stream()),
        (("imu_raw"), bounded(imu_messages(session / "ms25.csv", R, "velodyne"))),
    ]
    if not args.no_gps:
        streams.append((("gps_rtk_fix"), bounded(gps_messages(session / "gps_rtk.csv"))))

    # merge by timestamp so the bag is chronological
    def tag(topic, it):  # function scope avoids late-binding of `topic`/`it` in a genexp
        return ((t, topic, b) for t, b in it)

    merged = heapq.merge(*[tag(topic, it) for topic, it in streams], key=lambda x: x[0])
    counts = {}
    for t, topic, data in merged:
        writer.write(topic, data, t * 1000)  # ns
        counts[topic] = counts.get(topic, 0) + 1
        if topic == "points_raw" and counts[topic] % 500 == 0:
            print(f"  {counts[topic]}/{len(scans)} scans", flush=True)
    del writer  # flush + close
    # rosbag2 names the file <dir>_0.db3; add <dir>.db3 so `--input_bag <dir>/<dir>.db3` works too.
    real = out / f"{out.name}_0.db3"
    link = out / f"{out.name}.db3"
    if real.exists() and not link.exists():
        link.symlink_to(real.name)
    print("done:", counts, "->", out)


if __name__ == "__main__":
    main()
