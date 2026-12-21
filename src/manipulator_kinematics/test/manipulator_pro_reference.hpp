#pragma once

#include <vector>

#include "manipulator_kinematics/chain_kinematics.hpp"

// Rantai Manipulator Pro dari angka di Manipulator_Pro_Gripper_Parent.xacro
// (world -> base_link -> R6 ... R19 -> gripper_base_1). Dipakai untuk uji tanpa ROS.
inline manipulator_kinematics::ChainKinematics makeManipulatorProChain()
{
  using manipulator_kinematics::JointSpec;
  auto tf = [](double x, double y, double z) {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.translation() = Eigen::Vector3d(x, y, z);
      return T;
    };
  std::vector<JointSpec> j(6);
  j[0].name = "Revolute 6";  j[0].origin = tf(-0.000098, 0.027365, -0.034) * tf(0.0, -0.027265, 0.200704);
  j[0].axis = {0, 0, -1};    j[0].lower = -3.14159;  j[0].upper = 3.14159;
  j[1].name = "Revolute 7";  j[1].origin = tf(0.0, 0.069, 0.033);
  j[1].axis = {0, 1, 0};     j[1].lower = -1.570796; j[1].upper = 1.570796;
  j[2].name = "Revolute 8";  j[2].origin = tf(0.029998, -0.0121, 0.263498);
  j[2].axis = {0, 1, 0};     j[2].lower = 0.0;       j[2].upper = 3.05432;
  j[3].name = "Revolute 9";  j[3].origin = tf(-0.03, -0.057, 0.227);
  j[3].axis = {0, 0, -1};    j[3].lower = -3.14159;  j[3].upper = 3.14159;
  j[4].name = "Revolute 10"; j[4].origin = tf(0.0001, 0.057, 0.033);
  j[4].axis = {0, 1, 0};     j[4].lower = -1.570796; j[4].upper = 1.570796;
  j[5].name = "Revolute 19"; j[5].origin = tf(0.0, -0.057, 0.159);
  j[5].axis = {0, 0, 1};     j[5].lower = -3.14159;  j[5].upper = 3.14159;
  return manipulator_kinematics::ChainKinematics(j);
}
