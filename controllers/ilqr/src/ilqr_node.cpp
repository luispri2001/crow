#include <iostream>

#include <rclcpp/rclcpp.hpp>

#include "ilqr/cost.h"
#include "ilqr/dynamics.h"
#include "ilqr/ilqr.h"
#include "ilqr/utils.h"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("ilqr_node");

    int N = 15;
    double dt = 0.1;

    Dynamics dynamic;
    Cost cost;

    rclcpp::Rate rate(12);

    if (!init_dynamics(dynamic, node)) {
        rclcpp::shutdown();
        return 1;
    }

    if (!init_cost(cost, node)) {
        rclcpp::shutdown();
        return 1;
    }

    node->declare_parameter<double>("controller.iLQR.dt", dt);
    node->declare_parameter<int>("controller.iLQR.N", N);
    node->get_parameter("controller.iLQR.dt", dt);
    node->get_parameter("controller.iLQR.N", N);

    iLQR control(node, &dynamic, &cost, dt, N);

    RCLCPP_INFO(node->get_logger(), "%siLQR Created!%s", GREEN, RESET);

    while (rclcpp::ok()) {
        control.run();
        rclcpp::spin_some(node);
        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
