#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from wp_gen_core import WpGen


class WpGenNode(Node):
    def __init__(self):
        super().__init__('wp_gen')

        self.declare_parameter('row_height', 3.5)
        self.declare_parameter('row_width', 4.0)
        self.declare_parameter('img_height', 244)
        self.declare_parameter('img_width', 244)
        self.declare_parameter('waypoint_distance', 1.0)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('crop_lines_topic', '/crop_lines')
        self.declare_parameter('goal_topic', '/goal')
        self.declare_parameter('rate_hz', 8.0)

        self.wp_gen = WpGen(
            node=self,
            row_height=self.get_parameter('row_height').value,
            row_width=self.get_parameter('row_width').value,
            waypoint_distance=self.get_parameter('waypoint_distance').value,
            img_height=self.get_parameter('img_height').value,
            img_width=self.get_parameter('img_width').value,
            odom_topic=self.get_parameter('odom_topic').value,
            odom_frame_id=self.get_parameter('odom_frame_id').value,
            crop_lines_topic=self.get_parameter('crop_lines_topic').value,
            goal_topic=self.get_parameter('goal_topic').value,
        )

        rate_hz = self.get_parameter('rate_hz').value
        self.timer = self.create_timer(1.0 / rate_hz, self.wp_gen.run)


def main(args=None):
    rclpy.init(args=args)
    node = WpGenNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
