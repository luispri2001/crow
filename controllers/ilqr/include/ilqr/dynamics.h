#ifndef DYNAMICS_H
#define DYNAMICS_H

/**
 * @file dynamics.h
 * @brief Implementation of mobile robot dynamics.
 *
 * Authors: Francisco Affonso Pinto
 */

#include <iostream>
#include <string>

#include <Eigen/Dense>
#include <casadi/casadi.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace casadi;
using namespace Eigen;

typedef struct f_prime {
    MatrixXd f_x;
    MatrixXd f_u;
} f_prime_t;

class Dynamics
{
    protected:
        float _dt;
        std::string _model;
        f_prime_t _f_prime;

        Function _f, _f_x, _f_u, _ns;

        static constexpr int _Nx=3,
                             _Nu=2;

    public:
        Dynamics();
        Dynamics(double dt, std::string model);

        MatrixXd get_ns(std::vector<DM> input);
        MatrixXd get_f(std::vector<DM> input);
        f_prime_t get_f_prime(std::vector<DM> input);
};

#endif // DYNAMICS_H
