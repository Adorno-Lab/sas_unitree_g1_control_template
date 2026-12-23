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
#include <dqrobotics/DQ.h>
#include <dqrobotics/robot_modeling/DQ_SerialManipulatorDH.h>

namespace control_template
{

/**
 * @brief The UnitreeG1KinematicModel class computes the pose of the palms with the kinematic chains of the waist and
 *        the arms (unitree_kinematics).
 *
 * @see Adorno, B. V. (2011). Two-arm Manipulation: From Manipulators to Enhanced Human-Robot Collaboration
 *      [Contribution à la manipulation à deux bras : des manipulateurs à la collaboration homme-robot].
 *      PhD thesis, Université Montpellier 2. https://theses.hal.science/tel-00641678
 */
class UnitreeG1KinematicModel
{
private:
    DQ_robotics::DQ_SerialManipulatorDH waist_;
    DQ_robotics::DQ_SerialManipulatorDH left_arm_;
    DQ_robotics::DQ_SerialManipulatorDH right_arm_;
    DQ_robotics::DQ x_pelvis_{1};

public:
    UnitreeG1KinematicModel();

    void set_pelvis_pose(const DQ_robotics::DQ& x_pelvis);

    DQ_robotics::DQ fkm_torso(const Eigen::VectorXd& q_waist) const;
    DQ_robotics::DQ fkm_left_arm(const Eigen::VectorXd& q_waist, const Eigen::VectorXd& q_left_arm) const;
    DQ_robotics::DQ fkm_right_arm(const Eigen::VectorXd& q_waist, const Eigen::VectorXd& q_right_arm) const;
};

}
