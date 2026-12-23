cmake_minimum_required(VERSION 3.22...3.26)
project(control_template)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sas_core REQUIRED)
find_package(sas_common REQUIRED)
find_package(sas_robot_driver REQUIRED)
find_package(sas_tools REQUIRED)
find_package(sas_legged_msgs REQUIRED)
find_package(unitree_kinematics REQUIRED)


##### CPP BINARY #####
add_executable(control_template_node
    src/control_template_node.cpp
    src/control_template.cpp
    src/unitree_g1_kinematic_model.cpp
    )
target_link_libraries(control_template_node
    dqrobotics
    Eigen3::Eigen
    unitree_kinematics::unitree_kinematics
    )
ament_target_dependencies(control_template_node
    rclcpp
    sas_core
    sas_common
    sas_robot_driver
    sas_tools
    sas_legged_msgs
    )
install(TARGETS control_template_node
    DESTINATION lib/${PROJECT_NAME})
##END## CPP BINARY #####


install(DIRECTORY
    launch
    config
    DESTINATION share/${PROJECT_NAME}/
    )

ament_package()
