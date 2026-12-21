#pragma once

#include <random>
#include <string>
#include <vector>

#include "manipulator_kinematics/kinematics_solver.hpp"

namespace manipulator_kinematics
{

/// Satu sendi putar dalam rantai kinematika.
struct JointSpec
{
  std::string name;
  /// Transformasi tetap dari frame sendi sebelumnya ke frame sendi ini
  /// (sudah termasuk fixed joint di antaranya), sebelum rotasi q.
  Eigen::Isometry3d origin = Eigen::Isometry3d::Identity();
  Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
  double lower = -3.14159265358979323846;
  double upper = 3.14159265358979323846;
};

/// FK, Jacobian, dan IK (damped least squares) untuk rantai sendi putar.
/// Murni Eigen, tidak bergantung pada ROS, sehingga bisa diuji dengan gtest.
class ChainKinematics : public KinematicsSolver
{
public:
  ChainKinematics(
    std::vector<JointSpec> joints,
    const Eigen::Isometry3d & tail = Eigen::Isometry3d::Identity(),
    const Eigen::Vector3d & tcp_offset = Eigen::Vector3d::Zero());

  std::size_t dof() const override {return joints_.size();}
  const std::vector<std::string> & jointNames() const override {return names_;}

  Eigen::Isometry3d forward(const Eigen::VectorXd & q) const override;
  Eigen::MatrixXd jacobian(const Eigen::VectorXd & q) const override;
  IkResult inverse(
    const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
    const IkOptions & options) const override;
  std::vector<IkResult> inverseAll(
    const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
    const IkOptions & options, std::size_t max_solutions) const override;

  const std::vector<JointSpec> & joints() const {return joints_;}
  const Eigen::Vector3d & tcpOffset() const {return tcp_offset_;}
  void setTcpOffset(const Eigen::Vector3d & offset) {tcp_offset_ = offset;}

  Eigen::VectorXd clampToLimits(const Eigen::VectorXd & q) const;
  bool withinLimits(const Eigen::VectorXd & q, double margin = 1e-9) const;

  /// Rotasi gripper menghadap bawah dengan sumbu-x gripper mengarah `yaw_rad` di bidang XY.
  static Eigen::Matrix3d toolDownRotation(double yaw_rad);

private:
  /// Kumpulkan solusi unik dari banyak seed acak (satu mode, satu target).
  void collectSolutions(
    const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
    const IkOptions & options, int num_seeds, std::mt19937 & rng,
    std::vector<IkResult> & out) const;

  IkResult solveFrom(
    const Eigen::Vector3d & target, Eigen::VectorXd q, const IkOptions & options) const;

  std::vector<JointSpec> joints_;
  std::vector<std::string> names_;
  Eigen::Isometry3d tail_;
  Eigen::Vector3d tcp_offset_;
};

}  // namespace manipulator_kinematics
