#!/usr/bin/env python3
"""
Sends this robot's position to the other robot and logs the position it
receives back. Runs on both robots at the same time.

  On Robot 1:  python3 odom_share.py robot1 robot2
  On Robot 2:  python3 odom_share.py robot2 robot1

Everything received is written to odom_proof_<robot>.txt.
"""

import datetime
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


def get_yaw(q):
    """Convert the orientation quaternion to a heading in degrees."""
    siny = 2 * (q.w * q.z + q.x * q.y)
    cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(siny, cosy))


class OdomShare(Node):

    def __init__(self, me, other):
        super().__init__('odom_share')
        self.me = me
        self.other = other

        self.log = open(f'odom_proof_{me}.txt', 'w')
        header = f'Odometry log for {me.upper()}, receiving from {other.upper()}'
        self._write(header)
        self._write('=' * len(header))

        # The Create 3 publishes /odom as BEST_EFFORT. A subscriber asking for
        # the default RELIABLE will not connect to it, and ROS 2 gives no
        # warning when that happens.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.create_subscription(
            Odometry, f'/{me}/odom', self.on_my_odom, sensor_qos)
        self.sender = self.create_publisher(
            PoseStamped, f'/{me}/shared_pose', 10)

        self.create_subscription(
            PoseStamped, f'/{other}/shared_pose', self.on_other_pose, 10)

        print(f'\n{me.upper()} sharing position, listening for {other.upper()}\n')

    def _write(self, line):
        print(line)
        self.log.write(line + '\n')
        self.log.flush()

    def on_my_odom(self, msg):
        """Strip the odometry down to position and heading, and send it."""
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose = msg.pose.pose
        self.sender.publish(out)

    def on_other_pose(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        yaw = get_yaw(msg.pose.orientation)
        stamp = datetime.datetime.now().strftime('%H:%M:%S')

        self._write(f'[{stamp}]  {self.me.upper()} received {self.other.upper()} '
                    f'position ->  x = {x:+.2f} m,  y = {y:+.2f} m,  '
                    f'facing = {yaw:+.0f} deg')

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    if len(sys.argv) < 3:
        print('Usage: python3 odom_share.py <this_robot> <other_robot>')
        return

    me, other = sys.argv[1], sys.argv[2]

    rclpy.init()
    node = OdomShare(me, other)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print(f'\nStopped. Log saved to odom_proof_{me}.txt')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
