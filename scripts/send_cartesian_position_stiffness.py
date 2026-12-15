#!/usr/bin/env python3
"""Set diag(1000, 0, 1000) N/m while preserving the activation pose target.

Select axes with the controller's compliance_frame parameter before running.
Only gains are published; orientation gains and the pose target are preserved.
The zero-stiffness Y axis is free to move. Ctrl-C does not restore gains.
"""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class ComplianceFrameTest(Node):
    def __init__(self):
        super().__init__('compliance_frame_test', namespace='/fr3')
        self.declare_parameter('stiffness_topic', 'stiffness_pos')
        self.declare_parameter('stiffness_x', 1000.0)
        self.declare_parameter('stiffness_y', 0.0)
        self.declare_parameter('stiffness_z', 1000.0)
        self.declare_parameter('publish_delay', 2.0)
        self.declare_parameter('connection_timeout', 10.0)

        topic = str(self.get_parameter('stiffness_topic').value)
        if not topic:
            raise ValueError('stiffness_topic must not be empty')
        self.publisher = self.create_publisher(Float64MultiArray, topic, 1)
        self.topic_name = self.publisher.topic_name

        publish_delay = float(self.get_parameter('publish_delay').value)
        if not math.isfinite(publish_delay) or publish_delay <= 0.0:
            raise ValueError('publish_delay must be finite and greater than zero')
        self.connection_timeout = float(self.get_parameter('connection_timeout').value)
        if not math.isfinite(self.connection_timeout) or self.connection_timeout <= 0.0:
            raise ValueError('connection_timeout must be finite and greater than zero')

        self.wait_started_at = time.monotonic()
        self.timer = self.create_timer(publish_delay, self._publish_when_ready)
        self.get_logger().info(
            f'Waiting for a subscriber on {self.topic_name}; then will set '
            'positional stiffness without changing the existing Cartesian reference.')

    def _publish_when_ready(self):
        if self.publisher.get_subscription_count() == 0:
            if time.monotonic() - self.wait_started_at >= self.connection_timeout:
                self.timer.cancel()
                message = (
                    f'No subscriber appeared on {self.topic_name} within '
                    f'{self.connection_timeout:g} seconds. Check that the Cartesian '
                    'controller is active and that the sender uses the same ROS domain.')
                self.get_logger().error(message)
                raise RuntimeError(message)
            return

        stiffness = [
            float(self.get_parameter(name).value)
            for name in ('stiffness_x', 'stiffness_y', 'stiffness_z')
        ]
        if not all(math.isfinite(value) and value >= 0.0 for value in stiffness):
            raise ValueError('stiffness values must be finite and non-negative')

        message = Float64MultiArray()
        message.data = [
            stiffness[0], 0.0, 0.0,
            0.0, stiffness[1], 0.0,
            0.0, 0.0, stiffness[2],
        ]
        self.publisher.publish(message)
        self.timer.cancel()
        self.get_logger().info(
            f'Published positional stiffness diag({stiffness[0]}, '
            f'{stiffness[1]}, {stiffness[2]}) without changing the pose reference.')


def main(args=None):
    rclpy.init(args=args)
    node = ComplianceFrameTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
