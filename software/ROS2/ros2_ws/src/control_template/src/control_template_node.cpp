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

#include <stdexcept>
#include <rclcpp/rclcpp.hpp>
#include <sas_common/sas_common.hpp>
#include <sas_core/sas_shutdown_signaler.hpp>
#include "control_template.hpp"

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/
#include <signal.h>
static std::shared_ptr<sas::ShutdownSignaler> shutdown_signaler = std::make_shared<sas::ShutdownSignaler>();
void sig_handler(int)
{
    shutdown_signaler->shutdown();
}


int main(int argc, char** argv)
{
    if (signal(SIGINT, sig_handler) == SIG_ERR || signal(SIGTERM, sig_handler) == SIG_ERR)
        throw std::runtime_error("::Error setting the signal handlers.");

    // The signals are not handled by rclcpp, so that IDLE can still be requested when the loop ends.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<rclcpp::Node>("control_template_node");

    int exit_code = 0;
    try
    {
        control_template::ControlTemplateConfiguration configuration;
        sas::get_ros_parameter(node, "thread_sampling_time_sec", configuration.thread_sampling_time_sec);
        sas::get_ros_parameter(node, "legged_robot_prefix", configuration.legged_robot_prefix);
        sas::get_ros_parameter(node, "x_pelvis_prefix", configuration.x_pelvis_prefix);
        sas::get_ros_parameter(node, "x_left_arm_prefix", configuration.x_left_arm_prefix);
        sas::get_ros_parameter(node, "x_right_arm_prefix", configuration.x_right_arm_prefix);
        sas::get_ros_parameter(node, "limb_name", configuration.limb_name);
        sas::get_ros_parameter(node, "joint_index", configuration.joint_index);
        sas::get_ros_parameter(node, "amplitude", configuration.amplitude);
        sas::get_ros_parameter(node, "frequency", configuration.frequency);

        control_template::ControlTemplate controller(node, configuration, shutdown_signaler);
        controller.control_loop();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_STREAM(node->get_logger(), std::string("::Exception::") + e.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
