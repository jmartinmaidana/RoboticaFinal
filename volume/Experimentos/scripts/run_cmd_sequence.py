#!/usr/bin/env python3
"""Publica una secuencia de comandos de velocidad en /robot/cmd_vel."""

import argparse
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


def _build_e3_sequence():
    lap = [
        (3.0, 0.2, 0.0, 0.0),
        (3.0, 0.0, 0.2, 0.0),
        (6.0, -0.2, 0.0, 0.0),
        (6.0, 0.0, -0.2, 0.0),
        (3.0, 0.2, 0.0, 0.0),
        (3.0, 0.0, 0.2, 0.0),
    ]
    return [
        (5.0, 0.0, 0.0, 0.0),
        (4.0, 0.0, -0.2, 0.0),
        (4.0, -0.2, 0.0, 0.0),
        *(lap * 4),
        (3.0, 0.0, 0.0, 0.5),
        (3.0, 0.0, 0.0, -0.5),
        (5.0, 0.0, 0.0, 0.0),
    ]


SEQUENCES = {
    "velocidades": [
        (1.0, 0.0, 0.0, 0.0),
        (3.0, 0.2, 0.0, 0.0),
        (1.0, 0.0, 0.0, 0.0),
        (3.0, -0.2, 0.0, 0.0),
        (1.0, 0.0, 0.0, 0.0),
        (3.0, 0.0, 0.2, 0.0),
        (1.0, 0.0, 0.0, 0.0),
        (3.0, 0.0, -0.2, 0.0),
        (1.0, 0.0, 0.0, 0.0),
        (3.0, 0.0, 0.0, 0.5),
        (1.0, 0.0, 0.0, 0.0),
        (3.0, 0.2, 0.1, 0.3),
        (1.0, 0.0, 0.0, 0.0),
    ],
    "e3_localizacion": _build_e3_sequence(),
}


class CmdSequence(Node):
    def __init__(self, sequence, rate):
        super().__init__("cmd_sequence")
        self.publisher = self.create_publisher(Twist, "/robot/cmd_vel", 10)
        self.sequence = sequence
        self.index = 0
        self.segment_start = self.get_clock().now()
        self.last_index = -1
        self.done = False
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.publish_current(first=True)

    def publish_current(self, first=False):
        if self.index >= len(self.sequence):
            self.publish_zero()
            self.done = True
            self.timer.cancel()
            return
        duration, vx, vy, w = self.sequence[self.index]
        if first or self.index != self.last_index:
            self.get_logger().info(
                f"segmento {self.index}: {duration:.1f} s, "
                f"vx={vx:.2f}, vy={vy:.2f}, w={w:.2f}"
            )
            self.last_index = self.index
        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        cmd.angular.z = w
        self.publisher.publish(cmd)

    def publish_zero(self):
        self.publisher.publish(Twist())
        self.get_logger().info("secuencia terminada")

    def on_timer(self):
        if self.done:
            return
        now = self.get_clock().now()
        elapsed = (now - self.segment_start).nanoseconds * 1e-9
        duration = self.sequence[self.index][0]
        if elapsed >= duration:
            self.index += 1
            self.segment_start = now
        self.publish_current()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sequence", choices=sorted(SEQUENCES), default="velocidades"
    )
    parser.add_argument("--rate", type=float, default=20.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = CmdSequence(SEQUENCES[args.sequence], args.rate)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.publish_zero()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
