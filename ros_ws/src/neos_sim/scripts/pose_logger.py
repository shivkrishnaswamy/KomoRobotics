#!/usr/bin/env python3
"""
Logs the robot's pose from three sources for a whole drive, so localization can be compared against ground truth.

  ground truth : /sim/ground_truth      true world pose from Gazebo (OdometryPublisher system, sim only)
  ekf          : /odometry/filtered     wheel odometry + IMU fused by the EKF, in the odom frame (drifts)
  slam         : TF map -> base_link    SLAM's corrected pose (map -> odom from SLAM composed with odom -> base_link from the EKF)

Every 1/rate seconds it writes one CSV row with the LATEST value of each source. Sampling the latest values at the
same instant means no timestamp matching is needed afterwards. The sources publish at 50 Hz, so the latest values
are at most ~20 ms apart, which is 2 cm at the 1 m/s speed limit. The EKF / SLAM error being measured is much larger.

Values are written RAW (each in its own frame). plot_runs.py lines the frames up afterwards, so the alignment can be
changed without driving again.

Usage (sim and SLAM already running):
  ros2 run neos_sim pose_logger.py --ros-args -p use_sim_time:=true -p run:=drive1
Ctrl-C to stop. Output: /workspace/eval/<run>.csv
"""

import csv
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException

COLUMNS = ['t',
           'gt_x', 'gt_y', 'gt_yaw',
           'ekf_x', 'ekf_y', 'ekf_yaw',
           'slam_x', 'slam_y', 'slam_yaw']


def yaw_from_quat(q):
    # Heading (rotation about z) from a quaternion. The floor is flat, so roll and pitch are ignored
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseLogger(Node):
    def __init__(self):
        super().__init__('pose_logger')
        run = self.declare_parameter('run', 'run').value                    # CSV file name, one per drive
        out_dir = self.declare_parameter('out_dir', '/workspace/eval').value
        rate = self.declare_parameter('rate', 10.0).value                   # Rows per second
        overwrite = self.declare_parameter('overwrite', False).value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value

        os.makedirs(out_dir, exist_ok=True)
        self.path = os.path.join(out_dir, f'{run}.csv')
        # Refuse to overwrite by default, so re-using a run name can't silently destroy a previous drive
        if os.path.exists(self.path) and not overwrite:
            raise RuntimeError(f'{self.path} already exists. Pick another run:=name or pass -p overwrite:=true')
        self.file = open(self.path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(COLUMNS)

        self.gt = None    # Latest message from each source
        self.ekf = None
        self.rows = 0
        self.slam_rows = 0

        self.create_subscription(Odometry, '/sim/ground_truth', self.gt_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.ekf_cb, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0 / rate, self.sample)
        self.create_timer(5.0, self.status)
        self.get_logger().info(f'Logging to {self.path}. Ctrl-C to stop')

    def gt_cb(self, msg):
        self.gt = msg

    def ekf_cb(self, msg):
        self.ekf = msg

    @staticmethod
    def odom_xyyaw(msg):
        p = msg.pose.pose
        return [p.position.x, p.position.y, yaw_from_quat(p.orientation)]

    def slam_xyyaw(self):
        # Time() = the latest available transform. Returns None until SLAM has published map -> odom
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform
        return [t.translation.x, t.translation.y, yaw_from_quat(t.rotation)]

    def sample(self):
        if self.gt is None or self.ekf is None:
            return    # Nothing to compare against yet
        slam = self.slam_xyyaw()
        # t comes from the ground-truth stamp, which is always sim time, even if use_sim_time was forgotten
        stamp = self.gt.header.stamp
        row = [stamp.sec + stamp.nanosec * 1e-9] + self.odom_xyyaw(self.gt) + self.odom_xyyaw(self.ekf)
        row += slam if slam is not None else ['', '', '']    # Blank = SLAM not up yet, read back as NaN
        self.writer.writerow([f'{v:.4f}' if isinstance(v, float) else v for v in row])
        self.file.flush()    # Flush every row so a crash or Ctrl-C never loses the drive
        self.rows += 1
        self.slam_rows += slam is not None

    def status(self):
        if self.gt is None:
            self.get_logger().warn('No /sim/ground_truth yet. Is the sim running with the ground truth bridge?')
        elif self.ekf is None:
            self.get_logger().warn('No /odometry/filtered yet. Is the EKF running?')
        elif self.slam_rows == 0:
            self.get_logger().warn(f'No {self.map_frame} -> {self.base_frame} TF yet. Is SLAM running?')
        else:
            self.get_logger().info(f'{self.rows} rows logged ({self.slam_rows} with SLAM)')

    def close(self):
        self.file.close()
        self.get_logger().info(f'Saved {self.rows} rows to {self.path}')


def main():
    rclpy.init()
    node = PoseLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
