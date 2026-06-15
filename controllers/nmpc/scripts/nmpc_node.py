#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nmpc.nmpc_controller import NMPC


class NMPCNode(Node):
    def __init__(self):
        super().__init__('nmpc_node')

        self.declare_parameter('controller.NMPC.dt', 0.1)
        self.declare_parameter('controller.NMPC.N', 15)
        self.declare_parameter('controller.NMPC.Q_x', 3.0)
        self.declare_parameter('controller.NMPC.Q_y', 3.0)
        self.declare_parameter('controller.NMPC.Q_theta', 1.0)
        self.declare_parameter('controller.NMPC.R_v', 0.01)
        self.declare_parameter('controller.NMPC.R_omega', 0.5)
        self.declare_parameter('controller.NMPC.v_max', 0.8)
        self.declare_parameter('controller.NMPC.omega_max', 1.2)
        self.declare_parameter('odom.topic', '/terrasentia/will/odom')
        self.declare_parameter('odom.frame_id', '/terrasentia/will/odom')
        self.declare_parameter('goal_topic', '/terrasentia/goal')
        self.declare_parameter('path_topic', '/terrasentia/path')
        self.declare_parameter('cmd_vel_topic', '/terrasentia/cmd_vel')
        self.declare_parameter('time_topic', '/terrasentia/ilqr_time')
        self.declare_parameter('rate_hz', 12.0)

        self.control = NMPC(
            node=self,
            dt=self.get_parameter('controller.NMPC.dt').value,
            N=self.get_parameter('controller.NMPC.N').value,
            Q_x=self.get_parameter('controller.NMPC.Q_x').value,
            Q_y=self.get_parameter('controller.NMPC.Q_y').value,
            Q_theta=self.get_parameter('controller.NMPC.Q_theta').value,
            R_v=self.get_parameter('controller.NMPC.R_v').value,
            R_omega=self.get_parameter('controller.NMPC.R_omega').value,
            v_max=self.get_parameter('controller.NMPC.v_max').value,
            omega_max=self.get_parameter('controller.NMPC.omega_max').value,
            odom_topic=self.get_parameter('odom.topic').value,
            odom_frame_id=self.get_parameter('odom.frame_id').value,
            goal_topic=self.get_parameter('goal_topic').value,
            path_topic=self.get_parameter('path_topic').value,
            cmd_vel_topic=self.get_parameter('cmd_vel_topic').value,
            time_topic=self.get_parameter('time_topic').value,
        )

        rate_hz = self.get_parameter('rate_hz').value
        self.timer = self.create_timer(1.0 / rate_hz, self.control.run)


def main(args=None):
    rclpy.init(args=args)
    node = NMPCNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
