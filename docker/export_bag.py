"""Write the 3D scans, the wheel odometry and the extrinsic calibration of the sample bag to plain files.

usage: export_bag.py <bag.mcap> <output folder>
Scan times and wheel motion follow TimeStampHandler.cpp and LidarOdometryServer.cpp of the authors.
"""
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

LIDAR_TOPIC = "/lidar_points"


def to_matrix(translation, quaternion):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    matrix[:3, 3] = translation
    return matrix


def to_vector(matrix):
    return np.r_[matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_quat()]


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def read_messages(path, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, data


def read_transforms(path):
    static, wheel = {}, []
    for _, data in read_messages(path, ["/tf", "/tf_static"]):
        for item in deserialize_message(data, TFMessage).transforms:
            t, q = item.transform.translation, item.transform.rotation
            pose = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
            if item.header.frame_id == "odom" and item.child_frame_id == "base_link":
                wheel.append([seconds(item.header.stamp)] + pose)
            else:
                static[item.child_frame_id] = to_matrix(pose[:3], pose[3:])
    return static, np.array(wheel)


def main():
    bag, folder = Path(sys.argv[1]), Path(sys.argv[2])
    static, wheel = read_transforms(bag)
    link_to_footprint = static["base_footprint"]
    extrinsic = np.linalg.inv(link_to_footprint) @ static["hesai_lidar"]
    rotation = Slerp(wheel[:, 0], Rotation.from_quat(wheel[:, 4:8]))

    def wheel_pose(stamp):
        stamp = np.clip(stamp, wheel[0, 0], wheel[-1, 0])
        position = [np.interp(stamp, wheel[:, 0], wheel[:, k]) for k in (1, 2, 3)]
        return to_matrix(position, rotation(stamp).as_quat()) @ link_to_footprint

    outside = 0
    last = None
    lines = []
    with open(folder / "scans.bin", "wb") as out:
        for _, data in read_messages(bag, [LIDAR_TOPIC]):
            msg = deserialize_message(data, PointCloud2)
            dtype = np.dtype(
                {
                    "names": ["x", "y", "z", "timestamp"],
                    "formats": ["<f4", "<f4", "<f4", "<f8"],
                    "offsets": [0, 4, 8, 18],
                    "itemsize": msg.point_step,
                }
            )
            cloud = np.frombuffer(bytes(msg.data), dtype)
            times = cloud["timestamp"]
            begin, end = times.min(), times.max()
            stamp = seconds(msg.header.stamp)
            if abs(stamp - end) > 1e-8:
                stamp += end - begin
            if last is None:
                last = seconds(msg.header.stamp)
                np.r_[to_vector(extrinsic), to_vector(wheel_pose(last))].tofile(out)
            outside += not wheel[0, 0] <= last <= stamp <= wheel[-1, 0]
            delta = np.linalg.inv(wheel_pose(last)) @ wheel_pose(stamp)
            np.r_[stamp, to_vector(delta)].tofile(out)
            points = np.stack(
                [cloud["x"], cloud["y"], cloud["z"], ((times - begin) / (end - begin)).astype("<f4")], axis=1
            )
            points = points[np.isfinite(points).all(axis=1)]
            np.array([len(points)], "<u4").tofile(out)
            points.tofile(out)
            lines.append(np.r_[stamp, to_vector(wheel_pose(stamp))])
            last = stamp
    np.savetxt(folder / "wheel.txt", np.array(lines), fmt="%.6f" + " %.9f" * 7)
    path = np.linalg.norm(np.diff(np.array(lines)[:, 1:3], axis=0), axis=1).sum()
    print(f"{len(lines)} scans, wheel path {path:.1f} m, {outside} scans not covered by the wheel odometry")


if __name__ == "__main__":
    main()
