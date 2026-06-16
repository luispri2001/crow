#include "ilqr/ilqr.h"

#define PI 3.1415

iLQR::iLQR(rclcpp::Node::SharedPtr node, Dynamics* dynamic, Cost* cost,
            double dt, int N)
{
    _node = node;
    _dynamic = dynamic;
    _cost = cost;

    _dt = dt;
    _N = N;

    _v_max = cost->get_v_max();
    _omega_max = cost->get_omega_max();

    _v_ref = 0.2;
    _omega_ref = 0.0;

    _x    = VectorXd(_Nx);
    _x0   = VectorXd(_Nx);
    _xref = VectorXd(_Nx);

    _xs = MatrixXd(_N+1, _Nx);
    _us = MatrixXd(_N, _Nu);

    _xs_new = MatrixXd(_N+1, _Nx);
    _us_new = MatrixXd(_N, _Nu);

    _ks = MatrixXd::Zero(_N, _Nu);
    _Ks = Tensor<float, 3>(_N, _Nu, _Nx);

    _alphas = std::vector<float>(8);
    _ur = std::vector<float>(_Nu);

    for (int i = 0; i < 8; ++i) 
        _alphas[i] = std::pow(1.1, -std::pow(i, 2));

    _T = MatrixXd(3, 3);

    _node->declare_parameter<std::string>("odom.topic", "/odom");
    _node->declare_parameter<std::string>("odom.frame_id", "odom");
    _node->declare_parameter<std::string>("goal_topic", "/goal");
    _node->declare_parameter<std::string>("path_topic", "/path");
    _node->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    _node->declare_parameter<std::string>("time_topic", "/ilqr_time");
    _node->declare_parameter<int>("controller.iLQR.max_iter", 50);
    _node->declare_parameter<double>("controller.iLQR.tol", 0.01);
    _node->declare_parameter<double>("controller.iLQR.v_ref", 0.2);
    _node->declare_parameter<double>("controller.iLQR.shoot_fac", 0.1);

    double tol = 0.01;
    double v_ref = 0.2;

    _node->get_parameter("odom.topic", _odom_topic);
    _node->get_parameter("odom.frame_id", _frame_id);
    _node->get_parameter("goal_topic", _goal_topic);
    _node->get_parameter("path_topic", _path_topic);
    _node->get_parameter("cmd_vel_topic", _cmd_vel_topic);
    _node->get_parameter("time_topic", _time_topic);
    _node->get_parameter("controller.iLQR.max_iter", _max_iter);
    _node->get_parameter("controller.iLQR.tol", tol);
    _node->get_parameter("controller.iLQR.v_ref", v_ref);
    _node->get_parameter("controller.iLQR.shoot_fac", _shoot);

    _tol = static_cast<float>(tol);
    _v_ref = static_cast<float>(v_ref);
  
    _odom_msg.pose.pose.orientation.w = 1.0;

    _goal_msg.pose.position.x = 0.0;
    _goal_msg.pose.position.y = 0.0;
    _goal_msg.pose.orientation.w = 1.0;

    _goal_sub = _node->create_subscription<geometry_msgs::msg::PoseStamped>(
        _goal_topic,
        10,
        std::bind(&iLQR::_goal_callback, this, std::placeholders::_1));
    _odom_sub = _node->create_subscription<nav_msgs::msg::Odometry>(
        _odom_topic,
        10,
        std::bind(&iLQR::_odom_callback, this, std::placeholders::_1));

    _path_pub = _node->create_publisher<nav_msgs::msg::Path>(_path_topic, 5);
    _cmd_vel_pub = _node->create_publisher<geometry_msgs::msg::Twist>(_cmd_vel_topic, 5);
    _time_pub = _node->create_publisher<ilqr::msg::ControllerTime>(_time_topic, 5);
}

void iLQR::run()
{
    double odom_heading, goal_heading, heading;
    MatrixXd us(_N, _Nu);
    rclcpp::Time init = _node->now();

    odom_heading = this->_get_heading(_odom_msg.pose.pose);
    goal_heading = this->_get_heading(_goal_msg.pose);

    _x << _odom_msg.pose.pose.position.x,
          _odom_msg.pose.pose.position.y,
          odom_heading;

    _xref << _goal_msg.pose.position.x,
             _goal_msg.pose.position.y,
             goal_heading;

    us.setZero();

    _T << cos(odom_heading), sin(odom_heading), 0,
            -sin(odom_heading), cos(odom_heading), 0,
            0, 0, 1;

    _x0 = _T * (_xref - _x);

    _x0(2) = atan2(sin(_x0(2)), cos(_x0(2)));

    if (_x0(2) > 0)
        _omega_ref = 0.05;
    else
        _omega_ref = -0.05;

    _ur.at(0) = _v_ref;
    _ur.at(1) = _omega_ref;

    this->fit(us);

    _time_msg.time = static_cast<float>((_node->now() - init).seconds());

    _x0 = _x;
    this->_rollout(1);

    geometry_msgs::msg::PoseStamped pose;

    _path_msg.header.stamp = _node->now();
    _path_msg.header.frame_id = _frame_id;
    pose.header.frame_id = _frame_id;

    for (int n=0; n<_N; n++)
    {
        tf2::Quaternion q_euler;
        q_euler.setRPY(0.0, 0.0, _xs(n, 2));
        q_euler.normalize();

        pose.header.stamp = _node->now();
        pose.pose.position.x = _xs(n, 0);
        pose.pose.position.y = _xs(n, 1);

        pose.pose.orientation = tf2::toMsg(q_euler);

        _path_msg.poses.push_back(pose);
    }

    _path_pub->publish(_path_msg);
    _path_msg.poses.clear();

    _cmd_vel_msg.linear.x = _us(0, 0);
    _cmd_vel_msg.angular.z = _us(0, 1);

    _cmd_vel_pub->publish(_cmd_vel_msg);
    _time_pub->publish(_time_msg);

}

void iLQR::fit(MatrixXd us)
{
    _us = us;

    int iter;
    double regu      = 1.0;
    double max_regu  = 1000.0;
    double min_regu  = 0.001;

    this->_rollout(0);

    _J = _cost->trajectory_cost(_xs, _us, _xref);

    for (iter=0; iter<_max_iter; iter++)
    {
        this->_backward_pass(regu); 

        if (std::abs(_delta_J) < _tol)
        {
            break;
        }

        for (float alpha : _alphas)
        {
            this->_forward_pass(alpha);
            _J_new = _cost->trajectory_cost(_xs_new, _us_new, _xref);

            if (std::abs(_J_new) < std::abs(_J))
            {
                _J = _J_new;
                _xs = _xs_new;
                _us = _us_new;

                regu *= 0.7;

                break;
            }
        }

        regu *= 2.20;
        if (regu > max_regu)
        { 
            break;
        }
        regu = std::min(std::max(regu, min_regu), max_regu);
    }
}

void iLQR::_forward_pass(float alpha)
{
    int n, i, j;
    MatrixXd Ks(_Nu, _Nx), xs_aux(1, _Nx);

    std::vector<float> xs(_xs.cols());
    std::vector<float> us(_us.cols());
    std::vector<DM> input;

    _xs_new.row(0) = _xs.row(0);

    for (n=0; n<_N; n++)
    {
        for (i=0; i<_Nu; i++)
            for (j=0; j<_Nx; j++)
                Ks(i, j) = _Ks(n, i, j);

        xs_aux = (_xs_new.row(n) - _xs.row(n)).transpose();

        _us_new.row(n) = _us.row(n) + (Ks * xs_aux).transpose() + alpha * _ks.row(n);

        for (i=0; i<_Nx; i++)
            xs.at(i) = _xs_new(n, i);

        for (i=0; i<_Nu; i++)
            us.at(i) = _us_new(n, i);

        input = {DM(xs), DM(us), DM(_ur)};
        auto result = _dynamic->get_f(input);

        _xs_new.row(n+1) << result(0, 0), result(0, 1), result(0, 2);

    }
}

void iLQR::_backward_pass(float regu)
{    
    int n, i, j;
    double J=0;

    f_prime_t f_prime;
    l_prime_t l_prime;

    MatrixXd k, K;
    MatrixXd Q_x, Q_u, Q_xx, Q_uu, Q_ux; 
    MatrixXd Q_uu_reg, Q_ux_reg;

    std::vector<float> xs(_xs.cols());
    std::vector<float> us(_us.cols());
    std::vector<DM> input;
    
    MatrixXd Qf = _cost->get_Qf();
    
    MatrixXd s = (Qf * _xs.row(_N).transpose()).transpose();
    MatrixXd S = Qf;

    MatrixXd regu_I = regu * MatrixXd::Identity(3, 3);

    for (n=_N-1; n>=0; n--)
    {

        for (i=0; i<_Nx; i++)
            xs.at(i) = _xs(n, i);

        for (i=0; i<_Nu; i++)
            us.at(i) = _us(n, i);

        input = {DM(xs), DM(us), DM(_ur)};
        f_prime = _dynamic->get_f_prime(input);
        input = {DM(xs), DM(us)}; 
        l_prime = _cost->get_l_prime(input);

        Q_x = l_prime.l_x + s * f_prime.f_x;
        Q_u = l_prime.l_u + s * f_prime.f_u;

        Q_x.transposeInPlace();
        Q_u.transposeInPlace();

        Q_xx = l_prime.l_xx + f_prime.f_x.transpose() * S * f_prime.f_x;
        Q_uu = l_prime.l_uu + f_prime.f_u.transpose() * S * f_prime.f_u;
        Q_ux = l_prime.l_ux + f_prime.f_u.transpose() * S * f_prime.f_x;

        Q_uu_reg = Q_uu + f_prime.f_u.transpose() * regu_I * f_prime.f_u;
        Q_ux_reg = Q_ux + f_prime.f_u.transpose() * regu_I * f_prime.f_x;

        k = - Q_uu_reg.inverse() * Q_u;
        K = - Q_uu_reg.inverse() * Q_ux_reg;

        _ks.row(n) = k.transpose();
        for (i=0; i<_Nu; i++)
            for (j=0; j<_Nx; j++)
                _Ks(n, i, j) = K(i, j);


        s = Q_x + K.transpose() * Q_u + Q_ux.transpose() * k + K.transpose() * Q_uu * k;
        S = Q_xx + K.transpose() * Q_uu * K + K.transpose() * Q_ux + Q_ux.transpose() * K;

        s.transposeInPlace();

        J += (0.5 * (k.transpose() * Q_uu * k) + k.transpose() * Q_u)(0,0);
    }

    _delta_J = J;
}

void iLQR::_rollout(bool type)
{
    int n, i;
    std::vector<float> xs(_xs.cols());
    std::vector<float> us(_us.cols());
    std::vector<DM> input;

    MatrixXd result = MatrixXd(1, _Nx);

    _xs.row(0) = _x0;

    for (n=0; n<_N; n++)
    {
        for (i=0; i<_Nx; i++)
            xs.at(i) = _xs(n, i);

        for (i=0; i<_Nu; i++)
            us.at(i) = _us(n, i);

        if (type == 0)
        {
            input = {DM(xs), DM(us), DM(_ur)};   
            result = _dynamic->get_f(input);
        }
        else if (type == 1){
            input = {DM(xs), DM(us)};
            result = _dynamic->get_ns(input);
        }
        _xs.row(n+1) << result(0, 0), result(0, 1), result(0, 2);
    }
}

double iLQR::_single_shooting(double err_heading)
{  
    double abs_err = abs(err_heading);
    double res = ( exp(_shoot * abs_err) - 1) * (_cost->get_omega_max() / exp(_shoot * PI));

    return (err_heading >= 0) ? -res : res;
}

double iLQR::_get_heading(geometry_msgs::msg::Pose pose)
{    
    double roll, pitch, yaw;

    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q);

    tf2::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw);

    return yaw;
}

void iLQR::_goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    _goal_msg = *msg;
}

void iLQR::_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    _odom_msg = *msg;
}
