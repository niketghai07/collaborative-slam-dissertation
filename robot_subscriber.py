#!/usr/bin/env python3
"""
Listens on /robot1/status_msg and logs every message it receives.
Run on Robot 2:  python3 robot_subscriber.py
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RobotSubscriber(Node):

    def __init__(self):
        super().__init__('robot2_status_subscriber')

        self.subscription = self.create_subscription(
            String, '/robot1/status_msg', self.message_callback, 10)

        self.received = 0
        self.get_logger().info('Listening on /robot1/status_msg')

    def message_callback(self, msg):
        self.received += 1
        self.get_logger().info(f'Received #{self.received}: {msg.data}')


def main():
    rclpy.init()
    node = RobotSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
