#!/usr/bin/env python3
"""Registra comandos, objetivo, odometría, ground truth, EKF y covarianza."""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


FIELDS = [
    "cmd_vx", "cmd_vy", "cmd_w",
    "goal_x", "goal_y", "goal_theta",
    "odom_x", "odom_y", "odom_theta",
    "odom_vx", "odom_vy", "odom_w",
    "gt_x", "gt_y", "gt_theta",
    "gt_vx", "gt_vy", "gt_w",
    "ekf_x", "ekf_y", "ekf_theta",
    "cov_xx", "cov_xy", "cov_yy", "cov_tt",
]


class StateLogger(Node):
    def __init__(self, out_path, rate):
        super().__init__("state_logger")
        self.out_path = Path(out_path)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.out_path.open("w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["t"] + FIELDS)
        self.values = {key: None for key in FIELDS}
        self.sim_time = None
        self.start_monotonic = time.monotonic()

        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(Twist, "/robot/cmd_vel", self.on_cmd, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_subscription(Odometry, "/robot/odometry", self.on_odom, 10)
        self.create_subscription(Odometry, "/robot/ground_truth", self.on_gt, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/pose", self.on_pose, 10
        )
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f"state_logger: guardando en {self.out_path} a {rate:.1f} Hz"
        )

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_cmd(self, msg):
        self.values["cmd_vx"] = msg.linear.x
        self.values["cmd_vy"] = msg.linear.y
        self.values["cmd_w"] = msg.angular.z

    def on_goal(self, msg):
        self.values["goal_x"] = msg.pose.position.x
        self.values["goal_y"] = msg.pose.position.y
        self.values["goal_theta"] = yaw_from_quaternion(msg.pose.orientation)

    def on_odom(self, msg):
        self.values["odom_x"] = msg.pose.pose.position.x
        self.values["odom_y"] = msg.pose.pose.position.y
        self.values["odom_theta"] = yaw_from_quaternion(
            msg.pose.pose.orientation
        )
        self.values["odom_vx"] = msg.twist.twist.linear.x
        self.values["odom_vy"] = msg.twist.twist.linear.y
        self.values["odom_w"] = msg.twist.twist.angular.z

    def on_gt(self, msg):
        self.values["gt_x"] = msg.pose.pose.position.x
        self.values["gt_y"] = msg.pose.pose.position.y
        self.values["gt_theta"] = yaw_from_quaternion(
            msg.pose.pose.orientation
        )
        self.values["gt_vx"] = msg.twist.twist.linear.x
        self.values["gt_vy"] = msg.twist.twist.linear.y
        self.values["gt_w"] = msg.twist.twist.angular.z

    def on_pose(self, msg):
        self.values["ekf_x"] = msg.pose.pose.position.x
        self.values["ekf_y"] = msg.pose.pose.position.y
        self.values["ekf_theta"] = yaw_from_quaternion(
            msg.pose.pose.orientation
        )
        cov = msg.pose.covariance
        self.values["cov_xx"] = cov[0]
        self.values["cov_xy"] = cov[1]
        self.values["cov_yy"] = cov[7]
        self.values["cov_tt"] = cov[35]

    def on_timer(self):
        if self.sim_time is None:
            t = time.monotonic() - self.start_monotonic
        else:
            t = self.sim_time
        row = [f"{t:.6f}"]
        for key in FIELDS:
            value = self.values[key]
            row.append("" if value is None else f"{value:.6f}")
        self.writer.writerow(row)
        self.file.flush()

    def close(self):
        self.file.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="state_log.csv")
    parser.add_argument("--rate", type=float, default=100.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = StateLogger(args.out, args.rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
