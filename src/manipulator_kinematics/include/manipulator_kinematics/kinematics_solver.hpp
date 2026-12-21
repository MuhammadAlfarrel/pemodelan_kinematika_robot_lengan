#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstddef>
#include <string>
#include <vector>

namespace manipulator_kinematics
{

/// Mode orientasi saat IK.
///  kPositionOnly : hanya posisi (x, y, z) titik TCP yang dikejar.
///  kToolDown     : posisi + sumbu pendekatan gripper (z link ujung) menghadap
///                  ke bawah (-Z world). Putaran (yaw) di sekitar sumbu itu bebas.
///  kFullPose     : posisi + orientasi penuh `target_rotation`.
enum class IkMode
{
  kPositionOnly,
  kToolDown,
  kFullPose
};

struct IkOptions
{
  IkMode mode = IkMode::kToolDown;
  Eigen::Matrix3d target_rotation = Eigen::Matrix3d::Identity();  // dipakai jika kFullPose
  int max_iterations = 150;          // iterasi per percobaan
  int max_restarts = 30;             // percobaan ulang dengan seed lain (inverse())
  double position_tolerance = 1e-4;  // m
  double orientation_tolerance = 1e-3;  // rad
  double damping = 0.05;             // lambda pada DLS
  double max_step = 0.2;             // batas norma langkah sendi per iterasi (rad)
  double orientation_weight = 0.2;   // bobot galat orientasi terhadap posisi
  int seeds = 32;                     // jumlah seed untuk posisi saja dan full-pose
  int seeds_per_yaw = 8;              // jumlah seed untuk setiap sudut yaw di inverseAll()
  unsigned int random_seed = 42;
};

struct IkResult
{
  bool success = false;
  Eigen::VectorXd q;                 // solusi (atau percobaan terbaik jika gagal)
  int iterations = 0;                // iterasi pada percobaan terakhir
  int restarts_used = 0;             // 0 = berhasil dari seed awal
  double position_error = 0.0;       // m
  double orientation_error = 0.0;    // rad (sudut sumbu gripper vs -Z, atau galat rotasi penuh)
  double yaw_deg = 0.0;              // arah sumbu-x gripper di bidang XY world (derajat)
};

/// Antarmuka solver kinematika. Pemakai (node ROS, GUI) hanya bergantung
/// pada kelas ini, jadi implementasi bisa diganti (KDL, MoveIt, dll).
class KinematicsSolver
{
public:
  virtual ~KinematicsSolver() = default;

  virtual std::size_t dof() const = 0;
  virtual const std::vector<std::string> & jointNames() const = 0;

  /// Pose titik TCP di frame root (orientasi = orientasi link ujung).
  virtual Eigen::Isometry3d forward(const Eigen::VectorXd & q) const = 0;

  /// Jacobian geometrik 6xN di frame root: baris 0-2 linear, 3-5 angular.
  virtual Eigen::MatrixXd jacobian(const Eigen::VectorXd & q) const = 0;

  /// Satu solusi IK (dicoba dari `seed`, lalu dari seed acak jika gagal).
  virtual IkResult inverse(
    const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
    const IkOptions & options) const = 0;

  /// Banyak solusi IK yang berbeda, diurutkan dari yang terdekat ke `seed`.
  virtual std::vector<IkResult> inverseAll(
    const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
    const IkOptions & options, std::size_t max_solutions) const = 0;
};

}  // namespace manipulator_kinematics
