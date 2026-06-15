#ifndef COST_H
#define COST_H

/**
 * @file cost.h
 * @brief Quadratic cost function interface.
 *
 * Authors: Francisco Affonso Pinto
 */

#include <cmath>
#include <iostream>
#include <string>

#include <Eigen/Dense>
#include <casadi/casadi.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace casadi;
using namespace Eigen;

typedef struct l_prime {
    MatrixXd l_x;
    MatrixXd l_u;
    MatrixXd l_xx;
    MatrixXd l_uu;
    MatrixXd l_ux;
} l_prime_t;

class Cost
{
    protected:
        int _N;

        static constexpr int _Nx=3,
                             _Nu=2;

        float _v_max,
              _omega_max;

        l_prime_t _l_prime;
        SX _Qf, _Q, _R;

        Function _l, _lf, _l_x, _l_u, _l_xx, _l_uu, _l_ux;

    public:
        Cost();
        Cost(int N,
            float Qf_x, float Qf_y, float Qf_theta,
            float Q_x, float Q_y, float Q_theta,
            float R_v, float R_omega,
            float v_max, float omega_max,
            unsigned int eps, unsigned int t);

        l_prime_t get_l_prime(std::vector<DM> input);
        double trajectory_cost(MatrixXd x, MatrixXd u, VectorXd xref);
        MatrixXd get_Qf();
        float get_v_max();
        float get_omega_max();
};

#endif // COST_H
