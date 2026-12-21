cmake_minimum_required(VERSION 3.8)
project(manipulator_kinematics)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)

# Inti kinematika (FK, Jacobian, IK numerik), murni Eigen tanpa ROS.
add_library(kinematics_core STATIC src/chain_kinematics.cpp)
target_include_directories(kinematics_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS})

# Node ROS: menerima perintah FK/IK dari GUI, menghitung, dan menggerakkan arm_controller.
add_executable(kinematics_tool
  src/kinematics_tool_node.cpp
  src/urdf_chain_loader.cpp)
target_link_libraries(kinematics_tool kinematics_core)
ament_target_dependencies(kinematics_tool
  rclcpp rclcpp_action control_msgs trajectory_msgs sensor_msgs geometry_msgs
  std_msgs std_srvs visualization_msgs tf2 tf2_ros urdf)

install(TARGETS kinematics_tool DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chain_kinematics test/test_chain_kinematics.cpp)
  target_link_libraries(test_chain_kinematics kinematics_core)
  target_include_directories(test_chain_kinematics PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
endif()

ament_package()
