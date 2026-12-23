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

#pragma once
#include <memory>
#include <string>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sas_core/sas_clock.hpp>
#include <sas_core/sas_shutdown_signaler.hpp>
#include <sas_robot_driver/sas_robot_driver_client.hpp>
#include <sas_tools/sas_legged_robot_driver_client.hpp>

namespace control_template
{

struct ControlTemplateConfiguration
{
    double thread_sampling_time_sec;
    std::string legged_robot_prefix;  ///< e.g. "sas_g1/g1_1".
    std::string limb_name;            ///< e.g. "left_arm".
    int joint_index;                  ///< The joint of the limb that moves.
    double amplitude;                 ///< rad.
    double frequency;                 ///< Hz.
};

/**
 * @brief The ControlTemplate class moves one joint of a limb of the G1 with a sine, in STANDING.
 */
class ControlTemplate
{
private:
    std::shared_ptr<rclcpp::Node> node_;
    ControlTemplateConfiguration configuration_;
    std::shared_ptr<sas::ShutdownSignaler> shutdown_signaler_;
    sas::Clock clock_;

    std::unique_ptr<sas::LeggedRobotDriverClient> robot_client_;
    std::unique_ptr<sas::RobotDriverClient> limb_client_;

    void _spin_and_sleep();
    void _wait_for_robot();
    void _set_mode(const sas::LeggedRobotDriver::HIGH_LEVEL_MODE& mode);
    Eigen::VectorXd _compute_target(const Eigen::VectorXd& q_initial, const double& t) const;

public:
    ControlTemplate(const ControlTemplate&)=delete;
    ControlTemplate()=delete;

    ControlTemplate(const std::shared_ptr<rclcpp::Node>& node,
                    const ControlTemplateConfiguration& configuration,
                    const std::shared_ptr<sas::ShutdownSignaler>& shutdown_signaler);

    void control_loop();
};

}
