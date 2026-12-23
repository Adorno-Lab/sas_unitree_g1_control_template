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

#include "unitree_g1_kinematic_model.hpp"
#include <dqrobotics/robots/UnitreeG1Robot.h>

namespace control_template
{

using DQ_robotics::DQ;
using DQ_robotics::UnitreeG1Robot;

UnitreeG1KinematicModel::UnitreeG1KinematicModel():
    waist_(UnitreeG1Robot::kinematics(UnitreeG1Robot::LIMB::WAIST)),
    left_arm_(UnitreeG1Robot::kinematics(UnitreeG1Robot::LIMB::LEFT_ARM)),
    right_arm_(UnitreeG1Robot::kinematics(UnitreeG1Robot::LIMB::RIGHT_ARM))
{

}

void UnitreeG1KinematicModel::set_pelvis_pose(const DQ &x_pelvis)
{
    x_pelvis_ = x_pelvis;
}

DQ UnitreeG1KinematicModel::fkm_torso(const Eigen::VectorXd &q_waist) const
{
    return x_pelvis_*waist_.fkm(q_waist);
}

DQ UnitreeG1KinematicModel::fkm_left_arm(const Eigen::VectorXd &q_waist, const Eigen::VectorXd &q_left_arm) const
{
    return fkm_torso(q_waist)*left_arm_.fkm(q_left_arm);
}

DQ UnitreeG1KinematicModel::fkm_right_arm(const Eigen::VectorXd &q_waist, const Eigen::VectorXd &q_right_arm) const
{
    return fkm_torso(q_waist)*right_arm_.fkm(q_right_arm);
}

}
