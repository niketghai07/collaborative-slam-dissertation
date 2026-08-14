#!/usr/bin/env python3
"""
Publishes a numbered status message once a second on /robot1/status_msg.
Run on Robot 1:  python3 robot_publisher.py
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RobotPublisher(Node):

    def __init__(self):
        super().__init__('robot1_status_publisher')

        self.publisher = self.create_publisher(String, '/robot1/status_msg', 10)
        self.timer = self.create_timer(1.0, self.publish_message)
        self.count = 0

        self.get_logger().info('Publishing on /robot1/status_msg')

    def publish_message(self):
        msg = String()
        msg.data = (f'Hello from Robot 1. Message #{self.count} | '
                    f'Time: {time.strftime("%H:%M:%S")}')
        self.publisher.publish(msg)
        self.get_logger().info(f'Published: {msg.data}')
        self.count += 1


def main():
    rclpy.init()
    node = RobotPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
