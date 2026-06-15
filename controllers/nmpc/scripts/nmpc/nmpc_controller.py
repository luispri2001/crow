#!/usr/bin/env python3

import os
import time

import casadi as ca
import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from ilqr.msg import ControllerTime
from nav_msgs.msg import Odometry, Path
from tf_transformations import euler_from_quaternion, quaternion_from_euler


class NMPC:
    def __init__(
        self,
        node,
        dt=0.1,
        N=10,
        Q_x=1.0,
        Q_y=1.0,
        Q_theta=1.0,
        R_v=1.0,
        R_omega=1.0,
        v_max=1.0,
        omega_max=1.0,
        odom_topic='/terrasentia/odom',
        odom_frame_id='terrasentia/odom',
        goal_topic='/terrasentia/goal',
        path_topic='/terrasentia/path',
        cmd_vel_topic='/terrasentia/cmd_vel',
        time_topic='/terrasentia/ilqr_time',
    ):
        self.node = node
        self.dt = dt
        self.N = N

        self.Q = np.diag([Q_x, Q_y, Q_theta])
        self.R = np.diag([R_v, R_omega])

        self.odom_frame_id = odom_frame_id
        self.odom_subscriber = node.create_subscription(
            Odometry, odom_topic, self.odom_callback, 10
        )
        self.goal_subscriber = node.create_subscription(
            PoseStamped, goal_topic, self.goal_callback, 10
        )

        self.path_publisher = node.create_publisher(Path, path_topic, 1)
        self.cmd_vel_publisher = node.create_publisher(TwistStamped, cmd_vel_topic, 10)
        self.time_cost_publisher = node.create_publisher(
            ControllerTime, time_topic, 10
        )

        self.odom = Odometry()
        self.odom.pose.pose.orientation.w = 1.0
        self.goal = PoseStamped()
        self.goal.pose.orientation.w = 1.0
        self.cmd_vel = TwistStamped()
        self.nmpc_time = ControllerTime()

        os.environ['IPOPT_NUM_THREADS'] = '5'
        opti = ca.Opti()

        opt_states = opti.variable(N + 1, 3)
        self.opt_states = opt_states
        x = opt_states[:, 0]
        y = opt_states[:, 1]
        theta = opt_states[:, 2]

        opt_controls = opti.variable(N, 2)
        self.opt_controls = opt_controls
        v = opt_controls[:, 0]
        omega = opt_controls[:, 1]

        self.opt_x0 = opti.parameter(3)
        self.opt_xref = opti.parameter(3)

        x0 = self.opt_x0.T
        opti.subject_to(opt_states[0, :] == x0)

        for k in range(N):
            xs = opt_states[k, :]
            us = opt_controls[k, :]
            x_next = xs + self.f(xs, us).T * dt
            opti.subject_to(opt_states[k + 1, :] == x_next)

        obj = 0
        xref = self.opt_xref
        for k in range(N):
            xs = opt_states[k, :].T
            us = opt_controls[k, :].T
            obj += self.l((xs - xref), us)

        opti.minimize(obj)

        self.v_max = v_max
        self.omega_max = omega_max
        opti.subject_to(opti.bounded(0, v, v_max))
        opti.subject_to(opti.bounded(-omega_max, omega, omega_max))

        opts_setting = {
            'ipopt.max_iter': 50,
            'ipopt.print_level': 0,
            'print_time': 0,
            'ipopt.acceptable_tol': 1e-10,
            'ipopt.acceptable_obj_change_tol': 1e-8,
        }

        opti.solver('ipopt', opts_setting)
        self.opti = opti
        self.node.get_logger().info(f'Optimization problem {self.opti}')

    def run(self):
        start_time = time.time()

        x0 = self.state_from_pose(self.odom.pose.pose)
        xref = self.state_from_pose(self.goal.pose)

        u0 = np.zeros((self.N, 2))
        xs = np.tile(x0, (self.N + 1, 1))

        try:
            x, u = self.fit(xs, xref, x0, u0)
        except RuntimeError as exc:
            self.node.get_logger().error(f'NMPC solve failed: {exc}')
            return

        path_msg = Path()
        path_msg.header.stamp = self.node.get_clock().now().to_msg()
        path_msg.header.frame_id = self.odom_frame_id
        for xi in x:
            pose = self.pose_from_state(xi)
            path_msg.poses.append(pose)

        self.cmd_vel.header.stamp = self.node.get_clock().now().to_msg()
        self.cmd_vel.header.frame_id = self.odom_frame_id
        self.cmd_vel.twist.linear.x = float(u[0][0])
        self.cmd_vel.twist.angular.z = float(u[0][1])

        self.path_publisher.publish(path_msg)
        # self.cmd_vel_publisher.publish(self.cmd_vel)

        elapsed_time = time.time() - start_time
        self.nmpc_time.time = float(elapsed_time)
        self.time_cost_publisher.publish(self.nmpc_time)
        self.node.get_logger().info(
            f'NMPC Run | State {x0} | Reference {xref} | '
            f'Action control {u[0]} | Time {elapsed_time:.3f} seconds'
        )

    def state_from_pose(self, pose):
        position = pose.position
        orientation_q = pose.orientation
        orientation = [
            orientation_q.x,
            orientation_q.y,
            orientation_q.z,
            orientation_q.w,
        ]

        x_0 = position.x
        y_0 = position.y
        _, _, theta_0 = euler_from_quaternion(orientation)

        return np.array([x_0, y_0, theta_0])

    def pose_from_state(self, x):
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.node.get_clock().now().to_msg()
        pose_msg.header.frame_id = self.odom_frame_id

        pose_msg.pose.position.x = float(x[0])
        pose_msg.pose.position.y = float(x[1])

        orientation = quaternion_from_euler(0.0, 0.0, x[2])
        pose_msg.pose.orientation.x = orientation[0]
        pose_msg.pose.orientation.y = orientation[1]
        pose_msg.pose.orientation.z = orientation[2]
        pose_msg.pose.orientation.w = orientation[3]

        return pose_msg

    def odom_callback(self, msg):
        self.odom = msg

    def goal_callback(self, msg):
        self.goal = msg

    def fit(self, xs, xref, x0, u0):
        self.opti.set_value(self.opt_xref, xref)
        self.opti.set_value(self.opt_x0, x0)

        self.opti.set_initial(self.opt_controls, u0)
        self.opti.set_initial(self.opt_states, xs)

        sol = self.opti.solve()

        u = sol.value(self.opt_controls)
        x = sol.value(self.opt_states)
        return x, u

    def f(self, x, u):
        x1 = u[0] * ca.cos(x[2])
        x2 = u[0] * ca.sin(x[2])
        x3 = u[1]

        return ca.vertcat(x1, x2, x3)

    def l(self, x, u=0):
        return x.T @ self.Q @ x + u.T @ self.R @ u
