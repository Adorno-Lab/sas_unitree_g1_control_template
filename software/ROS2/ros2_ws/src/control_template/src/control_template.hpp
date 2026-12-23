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
#include <map>
#include <memory>
#include <string>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sas_common/sas_object_client.hpp>
#include <sas_core/sas_clock.hpp>
#include <sas_core/sas_shutdown_signaler.hpp>
#include <sas_robot_driver/sas_robot_driver_client.hpp>
#include <sas_tools/sas_legged_robot_driver_client.hpp>
#include "unitree_g1_kinematic_model.hpp"

namespace control_template
{

struct ControlTemplateConfiguration
{
    double thread_sampling_time_sec;
    std::string legged_robot_prefix;  ///< e.g. "sas_g1/g1_1".
    std::string x_pelvis_prefix;      ///< The pose of the pelvis (read).
    std::string x_left_arm_prefix;    ///< The frame of the left palm (sent).
    std::string x_right_arm_prefix;   ///< The frame of the right palm (sent).
    std::string limb_name;            ///< The limb that moves: "waist", "left_arm", or "right_arm".
    int joint_index;                  ///< The joint of the limb that moves.
    double amplitude;                 ///< rad.
    double frequency;                 ///< Hz.
};

/**
 * @brief The ControlTemplate class moves one joint of a limb of the G1 with a sine, in STANDING, and sends
 *        the pose of both palms to the scene.
 */
class ControlTemplate
{
private:
    std::shared_ptr<rclcpp::Node> node_;
    ControlTemplateConfiguration configuration_;
    std::shared_ptr<sas::ShutdownSignaler> shutdown_signaler_;
    sas::Clock clock_;

    std::unique_ptr<sas::LeggedRobotDriverClient> robot_client_;
    std::map<std::string, std::unique_ptr<sas::RobotDriverClient>> limb_clients_;

    sas::ObjectClient x_pelvis_client_;
    sas::ObjectClient x_left_arm_client_;
    sas::ObjectClient x_right_arm_client_;

    UnitreeG1KinematicModel robot_model_;

    void _spin_and_sleep();
    bool _robot_connected() const;
    void _wait_for_robot();
    void _set_mode(const sas::LeggedRobotDriver::HIGH_LEVEL_MODE& mode);
    void _send_arm_poses();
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
