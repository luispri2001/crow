#include "ilqr/utils.h"

template<typename T>
void declare_and_get(const rclcpp::Node::SharedPtr& node, const std::string& name, T& value)
{
    node->declare_parameter<T>(name, value);
    node->get_parameter(name, value);
}

bool init_dynamics(Dynamics& dynamic, const rclcpp::Node::SharedPtr& node)
{
    double dt = 0.1;
    std::string model = "error-tracking";

    try {
        declare_and_get(node, "controller.dynamics.dt", dt);
        declare_and_get(node, "controller.dynamics.model", model);
    } catch (const rclcpp::exceptions::ParameterTypeException& exc) {
        RCLCPP_ERROR(node->get_logger(), "Invalid dynamics parameter type: %s", exc.what());
        return false;
    }

    dynamic = Dynamics(dt, model);
    RCLCPP_INFO(node->get_logger(), "%sDynamic Model Object Created!%s", GREEN, RESET);
    return true;
}

bool init_cost(Cost& cost, const rclcpp::Node::SharedPtr& node)
{
    int N = 15;
    int eps = 100;
    int t = 100;
    double Qf_x = 5.0;
    double Qf_y = 5.0;
    double Qf_theta = 1.0;
    double Q_x = 1.0;
    double Q_y = 1.0;
    double Q_theta = 2.5;
    double R_v = 0.1;
    double R_omega = 0.5;
    double v_max = 0.8;
    double omega_max = 0.5;

    try {
        declare_and_get(node, "controller.cost.N", N);
        declare_and_get(node, "controller.cost.Qf_x", Qf_x);
        declare_and_get(node, "controller.cost.Qf_y", Qf_y);
        declare_and_get(node, "controller.cost.Qf_theta", Qf_theta);
        declare_and_get(node, "controller.cost.Q_x", Q_x);
        declare_and_get(node, "controller.cost.Q_y", Q_y);
        declare_and_get(node, "controller.cost.Q_theta", Q_theta);
        declare_and_get(node, "controller.cost.R_v", R_v);
        declare_and_get(node, "controller.cost.R_omega", R_omega);
        declare_and_get(node, "controller.cost.v_max", v_max);
        declare_and_get(node, "controller.cost.omega_max", omega_max);
        declare_and_get(node, "controller.cost.eps", eps);
        declare_and_get(node, "controller.cost.t", t);
    } catch (const rclcpp::exceptions::ParameterTypeException& exc) {
        RCLCPP_ERROR(node->get_logger(), "Invalid cost parameter type: %s", exc.what());
        return false;
    }

    cost = Cost(
        N,
        static_cast<float>(Qf_x),
        static_cast<float>(Qf_y),
        static_cast<float>(Qf_theta),
        static_cast<float>(Q_x),
        static_cast<float>(Q_y),
        static_cast<float>(Q_theta),
        static_cast<float>(R_v),
        static_cast<float>(R_omega),
        static_cast<float>(v_max),
        static_cast<float>(omega_max),
        static_cast<unsigned int>(eps),
        static_cast<unsigned int>(t));

    RCLCPP_INFO(node->get_logger(), "%sCost Object Created!%s", GREEN, RESET);
    return true;
}
