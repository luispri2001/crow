#ifndef UTILS_H
#define UTILS_H

/**
 * @file utils.h
 * @brief Utility functions for node initialization.
 *
 * Authors: Francisco Affonso Pinto
 */

#include <iostream>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "ilqr/cost.h"
#include "ilqr/dynamics.h"

#define RESET   "\033[0m"
#define RED     "\033[31m"
#define GREEN   "\033[32m"
#define YELLOW  "\033[33m"
#define BLUE    "\033[34m"
#define MAGENTA "\033[35m"
#define CYAN    "\033[36m"
#define WHITE   "\033[37m"

bool init_dynamics(Dynamics& dynamic, const rclcpp::Node::SharedPtr& node);
bool init_cost(Cost& cost, const rclcpp::Node::SharedPtr& node);

#endif // UTILS_H
