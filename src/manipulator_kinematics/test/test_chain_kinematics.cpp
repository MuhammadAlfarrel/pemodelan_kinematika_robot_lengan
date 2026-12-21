#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "manipulator_pro_reference.hpp"

using manipulator_kinematics::IkMode;
using manipulator_kinematics::IkOptions;

namespace
{
Eigen::VectorXd vec(std::initializer_list<double> v)
{
  Eigen::VectorXd q(v.size());
  int i = 0;
  for (double x : v) {q[i++] = x;}
  return q;
}
}  // namespace

TEST(ChainKinematics, ForwardZeroPose)
{
  auto chain = makeManipulatorProChain();
  const Eigen::Vector3d p = chain.forward(Eigen::VectorXd::Zero(6)).translation();
  EXPECT_NEAR(p.x(), 0.0, 1e-4);
  EXPECT_NEAR(p.y(), 0.0, 1e-4);
  EXPECT_NEAR(p.z(), 0.8822, 1e-4);
}

TEST(ChainKinematics, ForwardReferencePose)
{
  auto chain = makeManipulatorProChain();
  const Eigen::Vector3d p = chain.forward(vec({0.5, 0.6, 1.2, 0.0, -0.4, 0.0})).translation();
  EXPECT_NEAR(p.x(), 0.5178, 1e-4);
  EXPECT_NEAR(p.y(), -0.2830, 1e-4);
  EXPECT_NEAR(p.z(), 0.3973, 1e-4);
}

TEST(ChainKinematics, JacobianMatchesFiniteDifference)
{
  auto chain = makeManipulatorProChain();
  const Eigen::VectorXd q = vec({0.3, 0.4, 1.1, -0.5, 0.2, 0.7});
  const Eigen::MatrixXd J = chain.jacobian(q);
  const double h = 1e-6;
  for (int i = 0; i < 6; ++i) {
    Eigen::VectorXd qp = q, qm = q;
    qp[i] += h;
    qm[i] -= h;
    const Eigen::Vector3d num =
      (chain.forward(qp).translation() - chain.forward(qm).translation()) / (2 * h);
    EXPECT_NEAR((J.block<3, 1>(0, i) - num).norm(), 0.0, 1e-6) << "kolom " << i;
  }
}

TEST(ChainKinematics, IkRoundTripPositionOnly)
{
  auto chain = makeManipulatorProChain();
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  IkOptions opt;
  opt.mode = IkMode::kPositionOnly;
  int ok = 0, total = 50;
  for (int k = 0; k < total; ++k) {
    Eigen::VectorXd q(6);
    for (int i = 0; i < 6; ++i) {
      const auto & j = chain.joints()[i];
      q[i] = j.lower + u(rng) * (j.upper - j.lower);
    }
    const Eigen::Vector3d target = chain.forward(q).translation();
    const auto r = chain.inverse(target, Eigen::VectorXd::Zero(6), opt);
    if (r.success) {
      ++ok;
      EXPECT_LT((chain.forward(r.q).translation() - target).norm(), 2e-4);
      EXPECT_TRUE(chain.withinLimits(r.q));
    }
  }
  EXPECT_GE(ok, total - 2);
}

TEST(ChainKinematics, IkToolDownReachablePoint)
{
  auto chain = makeManipulatorProChain();
  IkOptions opt;  // kToolDown
  const Eigen::Vector3d target(0.30, 0.25, 0.12);
  const auto r = chain.inverse(target, Eigen::VectorXd::Zero(6), opt);
  ASSERT_TRUE(r.success);
  const Eigen::Isometry3d T = chain.forward(r.q);
  EXPECT_LT((T.translation() - target).norm(), 2e-4);
  EXPECT_LT(std::acos(-T.linear().col(2).z()), 2e-3);  // sumbu gripper menghadap -Z
  EXPECT_TRUE(chain.withinLimits(r.q));
}

TEST(ChainKinematics, IkUnreachablePointFails)
{
  auto chain = makeManipulatorProChain();
  const auto r = chain.inverse(Eigen::Vector3d(2.0, 0.0, 0.1), Eigen::VectorXd::Zero(6), IkOptions{});
  EXPECT_FALSE(r.success);
}

TEST(ChainKinematics, IkFullPoseHonoursYaw)
{
  auto chain = makeManipulatorProChain();
  IkOptions opt;
  opt.mode = IkMode::kFullPose;
  const double yaw = 0.7;
  opt.target_rotation = manipulator_kinematics::ChainKinematics::toolDownRotation(yaw);
  const Eigen::Vector3d target(0.30, 0.25, 0.12);
  const auto r = chain.inverse(target, Eigen::VectorXd::Zero(6), opt);
  ASSERT_TRUE(r.success);
  EXPECT_NEAR(r.yaw_deg, yaw * 180.0 / 3.14159265358979, 0.2);
}

TEST(ChainKinematics, InverseAllGivesDistinctValidSolutions)
{
  auto chain = makeManipulatorProChain();
  IkOptions opt;  // kToolDown
  const Eigen::Vector3d target(0.30, 0.25, 0.12);
  const auto sols = chain.inverseAll(target, Eigen::VectorXd::Zero(6), opt, 10);
  ASSERT_GE(sols.size(), 3u);
  for (std::size_t i = 0; i < sols.size(); ++i) {
    EXPECT_TRUE(chain.withinLimits(sols[i].q));
    EXPECT_LT((chain.forward(sols[i].q).translation() - target).norm(), 2e-4);
    for (std::size_t j = i + 1; j < sols.size(); ++j) {
      EXPECT_GT((sols[i].q - sols[j].q).cwiseAbs().maxCoeff(), 0.2);
    }
  }
}

TEST(ChainKinematics, InverseAllPositionOnlyReturnsRequestedCandidates)
{
  auto chain = makeManipulatorProChain();
  IkOptions opt;
  opt.mode = IkMode::kPositionOnly;
  opt.seeds = 32;
  const Eigen::Vector3d target(0.20, 0.30, 0.10);
  const auto sols = chain.inverseAll(target, Eigen::VectorXd::Zero(6), opt, 16);
  ASSERT_EQ(sols.size(), 16u);
  for (const auto & sol : sols) {
    EXPECT_TRUE(chain.withinLimits(sol.q));
    EXPECT_LT((chain.forward(sol.q).translation() - target).norm(), opt.position_tolerance);
  }
}

TEST(ChainKinematics, TcpOffsetMovesAlongApproachAxis)
{
  auto chain = makeManipulatorProChain();
  const Eigen::VectorXd q = vec({0.3, 0.4, 1.1, -0.5, 0.2, 0.7});
  const Eigen::Isometry3d flange = chain.forward(q);
  chain.setTcpOffset(Eigen::Vector3d(0, 0, 0.066));
  const Eigen::Isometry3d tcp = chain.forward(q);
  EXPECT_NEAR((tcp.translation() - flange.translation() - 0.066 * flange.linear().col(2)).norm(),
    0.0, 1e-9);
}
