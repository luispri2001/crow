#ifndef ILQR_H
#define ILQR_H

/**
 * @file ilqr.h
 * @brief Implementation of iLQR controller.
 *
 * Authors: Francisco Affonso Pinto
 */

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <casadi/casadi.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <ilqr/msg/controller_time.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <unsupported/Eigen/CXX11/Tensor>

#include "ilqr/cost.h"
#include "ilqr/dynamics.h"

using namespace casadi;
using namespace Eigen;

class iLQR
{
    protected:
        int _N,
            _max_iter;

        const int _Nx=3,
                  _Nu=2;

        float _dt,
              _v_max,
              _omega_max,
              _v_ref,
              _omega_ref,
              _tol;

        double _J=0,
               _J_new=0,
               _delta_J=0,
               _shoot;

        std::string _frame_id,
                    _odom_topic,
                    _goal_topic,
                    _path_topic,
                    _cmd_vel_topic,
                    _time_topic;

        Dynamics* _dynamic;
        Cost* _cost;

        rclcpp::Node::SharedPtr _node;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odom_sub;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr _goal_sub;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _cmd_vel_pub;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr _path_pub;
        rclcpp::Publisher<ilqr::msg::ControllerTime>::SharedPtr _time_pub;

        geometry_msgs::msg::PoseStamped _goal_msg;
        nav_msgs::msg::Odometry _odom_msg;
        nav_msgs::msg::Path _path_msg;
        geometry_msgs::msg::Twist _cmd_vel_msg;
        ilqr::msg::ControllerTime _time_msg;

        VectorXd _x0,
                 _xref,
                 _x;

        MatrixXd _u0, _ks, _xs, _us, _xs_new, _us_new, _T;
        Tensor<float, 3> _Ks;
        std::vector<float> _alphas, _ur;

        void _forward_pass(float alpha);
        void _backward_pass(float regu);
        void _rollout(bool type);
        double _single_shooting(double err_heading);
        double _get_heading(geometry_msgs::msg::Pose pose);

        void _goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
        void _odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

    public:
        iLQR(rclcpp::Node::SharedPtr node, Dynamics* dynamic, Cost* cost,
            double dt, int N);

        void run();
        void fit(MatrixXd us);
};

#endif // ILQR_H
