/*
#    Copyright (c) 2026 Adorno-Lab
#
#    This is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    This is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License.
#    If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Juan Jose Quiroz Omana (email: juanjose.quirozomana@manchester.ac.uk)
#
# ################################################################
*/

#include "control_template.hpp"
#include <cmath>
#include <stdexcept>
#include <vector>

namespace control_template
{

using MODE_BLACKLIST_FLAG = sas::RobotDriverClient::MODE_BLACKLIST_FLAG;
using HIGH_LEVEL_MODE = sas::LeggedRobotDriver::HIGH_LEVEL_MODE;

ControlTemplate::ControlTemplate(const std::shared_ptr<rclcpp::Node> &node,
                                 const ControlTemplateConfiguration &configuration,
                                 const std::shared_ptr<sas::ShutdownSignaler> &shutdown_signaler):
    node_(node),
    configuration_(configuration),
    shutdown_signaler_(shutdown_signaler),
    clock_(configuration.thread_sampling_time_sec)
{
    // The watchdog is triggered by another node.
    const std::vector<MODE_BLACKLIST_FLAG> blacklist{MODE_BLACKLIST_FLAG::WATCHDOG_CONTROL};
    robot_client_ = std::make_unique<sas::LeggedRobotDriverClient>(node_, configuration_.legged_robot_prefix, blacklist);
    limb_client_ = std::make_unique<sas::RobotDriverClient>(
        node_, configuration_.legged_robot_prefix + "/" + configuration_.limb_name, blacklist);
}

void ControlTemplate::_spin_and_sleep()
{
    rclcpp::spin_some(node_);
    clock_.update_and_sleep();
}

void ControlTemplate::_wait_for_robot()
{
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Waiting for the robot " << configuration_.legged_robot_prefix << ".");
    while (!shutdown_signaler_->should_shutdown() && (!robot_client_->is_enabled() || !limb_client_->is_enabled()))
        _spin_and_sleep();
}

void ControlTemplate::_set_mode(const HIGH_LEVEL_MODE &mode)
{
    const double request_period_sec = 1.0;
    double last_request_time = -request_period_sec;
    while (!shutdown_signaler_->should_shutdown() && robot_client_->get_high_level_mode() != mode)
    {
        const double t = clock_.get_elapsed_time_sec();
        if (t - last_request_time >= request_period_sec)
        {
            robot_client_->send_high_level_mode(mode);
            last_request_time = t;
        }
        _spin_and_sleep();
    }
}

Eigen::VectorXd ControlTemplate::_compute_target(const Eigen::VectorXd &q_initial, const double &t) const
{
    Eigen::VectorXd q_target = q_initial;
    q_target(configuration_.joint_index) += configuration_.amplitude*std::sin(2.0*M_PI*configuration_.frequency*t);

    const auto [q_min, q_max] = limb_client_->get_joint_limits();
    return q_target.cwiseMax(q_min).cwiseMin(q_max);
}

void ControlTemplate::control_loop()
{
    clock_.init();
    _wait_for_robot();
    if (shutdown_signaler_->should_shutdown())
        return;

    const Eigen::VectorXd q_initial = limb_client_->get_joint_positions();
    if (configuration_.joint_index < 0 || configuration_.joint_index >= q_initial.size())
        throw std::runtime_error("ControlTemplate: joint_index is out of range for " + configuration_.limb_name + ".");

    _set_mode(HIGH_LEVEL_MODE::STANDING);
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Control loop running.");

    const double t_initial = clock_.get_elapsed_time_sec();
    while (!shutdown_signaler_->should_shutdown())
    {
        const Eigen::VectorXd q = limb_client_->get_joint_positions();
        const DQ_robotics::DQ r = robot_client_->get_orientation();

        const Eigen::VectorXd q_target = _compute_target(q_initial, clock_.get_elapsed_time_sec() - t_initial);
        if (robot_client_->is_limb_commandable(configuration_.limb_name))
            limb_client_->send_target_joint_positions(q_target);

        RCLCPP_INFO_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                    "::" << configuration_.limb_name << " q = " << q.transpose() << ", base orientation = " << r);
        _spin_and_sleep();
    }

    robot_client_->send_high_level_mode(HIGH_LEVEL_MODE::IDLE);
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Requested IDLE.");
}

}
