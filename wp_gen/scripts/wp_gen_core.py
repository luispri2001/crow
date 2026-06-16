#!/usr/bin/env python3

from __future__ import print_function

import math

import colorful as cf
import numpy as np
if not hasattr(np, 'float'):
    np.float = float
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from wp_gen.msg import CropLine


class WpGen:
    def __init__(
        self,
        node,
        row_height,
        row_width,
        waypoint_distance,
        img_height,
        img_width,
        odom_topic,
        odom_frame_id,
        crop_lines_topic,
        goal_topic,
    ):
        """
        Generates waypoints using crop lines predicted from LiDAR data.
        Crop lines are represented as y = mx + b in image coordinates.
        """
        self.node = node

        self.row_height = row_height
        self.row_width = row_width
        self.img_height = img_height
        self.img_width = img_width

        self.old_m1 = 0
        self.old_m2 = 0

        self.odom_sub = node.create_subscription(
            Odometry, odom_topic, self.odom_callback, 10
        )
        self.line_sub = node.create_subscription(
            CropLine, crop_lines_topic, self.line_callback, 10
        )
        self.goal_pub = node.create_publisher(PoseStamped, goal_topic, 10)

        self.odom_msg = Odometry()
        self.line_msg = CropLine()
        self.goal_msg = PoseStamped()
        self.goal_msg.header.frame_id = odom_frame_id

        self.D = waypoint_distance
        self.run_en = False

        self.node.get_logger().info(str(cf.green('Waypoint Generator created!')))

    def run(self, show=False, verbose=False):
        if not self.run_en:
            self.node.get_logger().debug('Without new crop lines')
            return

        self.node.get_logger().info(str(cf.green('New crop lines')))

        m1 = self.line_msg.m1
        c1 = self.line_msg.b1
        m2 = self.line_msg.m2
        c2 = self.line_msg.b2

        self.node.get_logger().info(
            str(cf.yellow(
                f'Calculating waypoint (Line1 m={m1}, b={c1}; '
                f'Line2 m={m2}, b={c2})'
            ))
        )

        target = self.get_target(m1, m2, c1, c2)
        if target is None:
            self.run_en = False
            return

        x, y = target

        self.node.get_logger().info(str(cf.orange(f'Y={y}, X={x}')))

        q = (
            self.odom_msg.pose.pose.orientation.x,
            self.odom_msg.pose.pose.orientation.y,
            self.odom_msg.pose.pose.orientation.z,
            self.odom_msg.pose.pose.orientation.w,
        )
        _, _, heading_global = euler_from_quaternion(q)

        heading = np.arctan2(x, y)

        self.goal_msg.header.stamp = self.node.get_clock().now().to_msg()
        self.goal_msg.pose.position.x = (
            self.odom_msg.pose.pose.position.x
            + x * np.sin(heading_global)
            + y * np.cos(heading_global)
        )
        self.goal_msg.pose.position.y = (
            self.odom_msg.pose.pose.position.y
            - (x * np.cos(heading_global) - y * np.sin(heading_global))
        )

        q = quaternion_from_euler(0.0, 0.0, -heading + heading_global)

        self.goal_msg.pose.orientation.x = q[0]
        self.goal_msg.pose.orientation.y = q[1]
        self.goal_msg.pose.orientation.z = q[2]
        self.goal_msg.pose.orientation.w = q[3]

        self.goal_pub.publish(self.goal_msg)
        self.run_en = False

        if verbose:
            print(
                f'New waypoint x={x} y={y}, '
                f'heading={heading + heading_global} -- '
                f'heading{heading} + global_heading{heading_global}'
            )

    def get_target(self, m1, m2, c1, c2):
        m, c = self._convert_origin(m1, m2, c1, c2)

        x_regu = self.img_width / self.row_width
        y_regu = self.img_height / self.row_height

        roots = self._solve_quadratic(
            1 + m**2 * (x_regu**2 / y_regu**2),
            2 * m * c * (x_regu / y_regu**2),
            c**2 / y_regu**2 - self.D**2,
        )
        if roots is None:
            return None

        x1, x2 = roots

        y1 = x1 * m * x_regu + c
        y2 = x2 * m * x_regu + c

        if 0 <= y1 <= self.img_height:
            return x1, y1 / y_regu
        if 0 <= y2 <= self.img_height:
            return x2, y2 / y_regu

        self.node.get_logger().error("Waypoint doesn't match with crop lines")
        return None

    def line_callback(self, msg):
        self.line_msg = msg
        self.run_en = True

    def odom_callback(self, msg):
        self.odom_msg = msg

    def _convert_origin(self, m1, m2, c1, c2):
        print(f'Receive {m1}, {m2}, {c1}, {c2}')

        m = -(m1 + m2) / 2
        c = -(c1 + c2) / 2

        aux = -c / self.img_height
        c += aux * self.img_width

        return m, c

    def _solve_quadratic(self, a, b, c):
        discriminant = (b**2) - (4 * a * c)
        if discriminant < 0:
            self.node.get_logger().error('Waypoint quadratic has no real roots')
            return None

        sol1 = (-b - math.sqrt(discriminant)) / (2 * a)
        sol2 = (-b + math.sqrt(discriminant)) / (2 * a)

        return sol1, sol2


Wp_gen = WpGen
