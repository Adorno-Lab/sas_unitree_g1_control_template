![GitHub License](https://img.shields.io/github/license/Adorno-Lab/sas_unitree_g1_control_template)![Static Badge](https://img.shields.io/badge/ROS2-Jazzy-blue)![Static Badge](https://img.shields.io/badge/powered_by-DQ_Robotics-red)![Static Badge](https://img.shields.io/badge/SmartArmStack-green)![Static Badge](https://img.shields.io/badge/Ubuntu-24.04_LTS-orange)

# sas_unitree_g1_control_template

Basic control template for the Unitree G1 (29 DoF), with ROS 2 Jazzy and SmartArmStack (SAS), and a CoppeliaSim scene
that simulates the driver of the robot.

| Folder | Content |
|---|---|
| [software/ROS2/ros2_ws/src/control_template](software/ROS2/ros2_ws/src/control_template) | The controller |
| [scenes](scenes) | The CoppeliaSim scene |
| [docker/control_template](docker/control_template) | The Dockerfile and the compose file |

## Run the simulation

Requirements: Ubuntu (amd64) with an X server, and [Docker](https://docs.docker.com/engine/install/ubuntu/) with the
compose plugin. The images need about 20 GB of disk.

> [!WARNING]
> Do not run the driver of the real robot at the same time on the same `ROS_DOMAIN_ID`: the topics are the same,
> and the controller would command the real robot.

Clone the repository:

```shell
git clone https://github.com/Adorno-Lab/sas_unitree_g1_control_template.git ~/git/sas_unitree_g1_control_template
```

Close any other CoppeliaSim (both would use the port 23000), and run:

```shell
cd ~/git/sas_unitree_g1_control_template/docker/control_template
xhost +local:root
docker compose up --build
```

CoppeliaSim opens the scene and starts the simulation. The controller waits for the simulated driver, requests
`STANDING`, moves the left elbow with a sine, and shows the frames of both palms (`x_ref_left_arm` and
`x_ref_right_arm`).

Press `Ctrl+C` to stop. The controller requests `IDLE` before it stops. To remove the containers:

```shell
docker compose down
```

After a change in the package or in its configuration, run `docker compose up --build` again. The scene is mounted, so
the changes saved from CoppeliaSim land in the repository.

## Write your controller

- `ControlTemplate::_compute_target()` in
  [control_template.cpp](software/ROS2/ros2_ws/src/control_template/src/control_template.cpp): the control law.
- [control_template.yaml](software/ROS2/ros2_ws/src/control_template/config/control_template.yaml): the parameters
  (limb, joint, amplitude, frequency, and topic prefixes).
- `UnitreeG1KinematicModel`: the pose of the torso and of both palms, from the kinematic chains of
  [unitree_kinematics](https://github.com/Adorno-Lab/unitree_kinematics).

The waist and the arms accept targets only in `STANDING`. The controller does not trigger the watchdog of the driver.

## Kinematic model

The modelling is based on dual quaternion algebra, following the PhD thesis of Bruno V. Adorno:

> Bruno Vilhena Adorno. Two-arm Manipulation: From Manipulators to Enhanced Human-Robot Collaboration. Automatic.
> Université Montpellier II - Sciences et Techniques du Languedoc, 2011.
> [HAL: tel-00641678](https://theses.hal.science/tel-00641678)

The pose of each palm is the product of the pose of the pelvis and the poses given by the kinematic chains of the waist
and of the arm.

## Related components

| Component | Description |
|---|---|
| [DQ Robotics](https://dqrobotics.github.io) | Library for robot modelling and control with dual quaternion algebra. The kinematic model uses it. |
| [SmartArmStack (SAS)](https://smartarmstack.github.io) | ROS 2 packages for robot control: the clients of the limbs and of the frames of the scene, and the clock of the control loop. |
| [unitree_drivers](https://github.com/Adorno-Lab/unitree_drivers) | C++ classes that wrap the Unitree SDK: locomotion, arm and waist control, low-level joint control, and state and IMU telemetry. |
| [sas_robot_driver_unitree_g1](https://github.com/Adorno-Lab/sas_robot_driver_unitree_g1) | SAS driver of the real G1, on top of `unitree_drivers`. The scene simulates its topics. |
| [sas_tools](https://github.com/Adorno-Lab/sas_tools) | The standard for legged robot drivers. The controller reads and commands the robot with its `LeggedRobotDriverClient`. |
| [haptic_tools](https://github.com/Adorno-Lab/haptic_tools) | ROS 2 tools for teleoperation with a haptic device. Not used by the template. |

DQ Robotics:

> Bruno Vilhena Adorno and Murilo Marques Marinho. DQ Robotics: A Library for Robot Modeling and Control. IEEE Robotics &
> Automation Magazine, vol. 28, no. 3, pp. 102-116, 2021.
> [doi: 10.1109/MRA.2020.2997920](https://doi.org/10.1109/MRA.2020.2997920)

SmartArmStack:

> Murilo Marques Marinho, Juan José Quiroz-Omaña, and Kanako Harada. A Multiarm Robotic Platform for Scientific
> Exploration: Its Design, Digital Twins, and Validation. IEEE Robotics & Automation Magazine, vol. 31, no. 4, pp. 10-20,
> 2024. [doi: 10.1109/MRA.2023.3336472](https://doi.org/10.1109/MRA.2023.3336472)
