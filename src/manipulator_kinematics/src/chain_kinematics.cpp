#include "manipulator_kinematics/chain_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace manipulator_kinematics
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

Eigen::Isometry3d rotationAbout(const Eigen::Vector3d & axis, double q)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(q, axis).toRotationMatrix();
  return T;
}

}  // namespace

ChainKinematics::ChainKinematics(
  std::vector<JointSpec> joints, const Eigen::Isometry3d & tail,
  const Eigen::Vector3d & tcp_offset)
: joints_(std::move(joints)), tail_(tail), tcp_offset_(tcp_offset)
{
  for (auto & j : joints_) {
    if (j.axis.norm() < 1e-12) {
      throw std::invalid_argument("Sumbu sendi " + j.name + " bernilai nol");
    }
    j.axis.normalize();
    names_.push_back(j.name);
  }
}

Eigen::Matrix3d ChainKinematics::toolDownRotation(double yaw_rad)
{
  // Rz(yaw) * Rx(pi): sumbu-z gripper ke -Z world, sumbu-x gripper di arah yaw.
  return (Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

Eigen::Isometry3d ChainKinematics::forward(const Eigen::VectorXd & q) const
{
  if (static_cast<std::size_t>(q.size()) != joints_.size()) {
    throw std::invalid_argument("forward(): ukuran q tidak sama dengan jumlah sendi");
  }
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    T = T * joints_[i].origin * rotationAbout(joints_[i].axis, q[i]);
  }
  T = T * tail_;
  Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
  tcp.translation() = tcp_offset_;
  return T * tcp;
}

Eigen::MatrixXd ChainKinematics::jacobian(const Eigen::VectorXd & q) const
{
  const std::size_t n = joints_.size();
  if (static_cast<std::size_t>(q.size()) != n) {
    throw std::invalid_argument("jacobian(): ukuran q tidak sama dengan jumlah sendi");
  }
  std::vector<Eigen::Vector3d> z(n), p(n);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  for (std::size_t i = 0; i < n; ++i) {
    T = T * joints_[i].origin;
    z[i] = T.linear() * joints_[i].axis;
    p[i] = T.translation();
    T = T * rotationAbout(joints_[i].axis, q[i]);
  }
  Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
  tcp.translation() = tcp_offset_;
  const Eigen::Vector3d pe = (T * tail_ * tcp).translation();

  Eigen::MatrixXd J(6, n);
  for (std::size_t i = 0; i < n; ++i) {
    J.block<3, 1>(0, i) = z[i].cross(pe - p[i]);
    J.block<3, 1>(3, i) = z[i];
  }
  return J;
}

Eigen::VectorXd ChainKinematics::clampToLimits(const Eigen::VectorXd & q) const
{
  Eigen::VectorXd out = q;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    out[i] = std::min(std::max(out[i], joints_[i].lower), joints_[i].upper);
  }
  return out;
}

bool ChainKinematics::withinLimits(const Eigen::VectorXd & q, double margin) const
{
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    if (q[i] < joints_[i].lower - margin || q[i] > joints_[i].upper + margin) {
      return false;
    }
  }
  return true;
}

IkResult ChainKinematics::solveFrom(
  const Eigen::Vector3d & target, Eigen::VectorXd q, const IkOptions & opt) const
{
  const Eigen::Vector3d down(0.0, 0.0, -1.0);
  const double w = opt.orientation_weight;

  IkResult res;
  q = clampToLimits(q);

  for (int it = 0; it <= opt.max_iterations; ++it) {
    const Eigen::Isometry3d T = forward(q);
    const Eigen::Vector3d ep = target - T.translation();
    const Eigen::Vector3d a = T.linear().col(2);  // sumbu pendekatan gripper

    Eigen::Vector3d eo = Eigen::Vector3d::Zero();
    double ori_err = 0.0;
    if (opt.mode == IkMode::kToolDown) {
      // Vektor rotasi yang memutar `a` ke arah `down` (putaran di sekitar `a` bebas).
      const Eigen::Vector3d c = a.cross(down);
      const double s = c.norm();
      ori_err = std::atan2(s, a.dot(down));
      Eigen::Vector3d axis;
      if (s > 1e-6) {
        axis = c / s;
      } else {
        axis = a.cross(Eigen::Vector3d::UnitX());
        if (axis.norm() < 1e-6) {axis = a.cross(Eigen::Vector3d::UnitY());}
        axis.normalize();
      }
      eo = ori_err * axis;
    } else if (opt.mode == IkMode::kFullPose) {
      const Eigen::AngleAxisd aa(opt.target_rotation * T.linear().transpose());
      ori_err = std::fabs(aa.angle());
      eo = aa.angle() * aa.axis();
    }

    res.q = q;
    res.iterations = it;
    res.position_error = ep.norm();
    res.orientation_error = ori_err;
    res.yaw_deg = std::atan2(T.linear()(1, 0), T.linear()(0, 0)) * 180.0 / kPi;

    const bool use_ori = (opt.mode != IkMode::kPositionOnly);
    if (ep.norm() < opt.position_tolerance &&
      (!use_ori || ori_err < opt.orientation_tolerance))
    {
      res.success = true;
      return res;
    }
    if (it == opt.max_iterations) {break;}

    const Eigen::MatrixXd J = jacobian(q);
    Eigen::MatrixXd Jt;
    Eigen::VectorXd e;
    if (opt.mode == IkMode::kToolDown) {
      const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() - a * a.transpose();
      Jt.resize(6, J.cols());
      Jt.topRows(3) = J.topRows(3);
      Jt.bottomRows(3) = w * (P * J.bottomRows(3));
      e.resize(6);
      e.head(3) = ep;
      e.tail(3) = w * eo;
    } else if (opt.mode == IkMode::kFullPose) {
      Jt.resize(6, J.cols());
      Jt.topRows(3) = J.topRows(3);
      Jt.bottomRows(3) = w * J.bottomRows(3);
      e.resize(6);
      e.head(3) = ep;
      e.tail(3) = w * eo;
    } else {
      Jt = J.topRows(3);
      e = ep;
    }

    const Eigen::MatrixXd JJt =
      Jt * Jt.transpose() +
      opt.damping * opt.damping * Eigen::MatrixXd::Identity(Jt.rows(), Jt.rows());
    Eigen::VectorXd dq = Jt.transpose() * JJt.ldlt().solve(e);

    const double norm = dq.norm();
    if (norm > opt.max_step) {dq *= opt.max_step / norm;}
    q = clampToLimits(q + dq);
  }
  res.success = false;
  return res;
}

IkResult ChainKinematics::inverse(
  const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
  const IkOptions & opt) const
{
  const std::size_t n = joints_.size();
  if (static_cast<std::size_t>(seed.size()) != n) {
    throw std::invalid_argument("inverse(): ukuran seed tidak sama dengan jumlah sendi");
  }
  std::mt19937 rng(opt.random_seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);

  auto score = [&](const IkResult & r) {
      return r.position_error + opt.orientation_weight * r.orientation_error;
    };

  IkResult best;
  best.q = clampToLimits(seed);
  best.position_error = std::numeric_limits<double>::infinity();

  for (int attempt = 0; attempt <= opt.max_restarts; ++attempt) {
    Eigen::VectorXd q0(n);
    if (attempt == 0) {
      q0 = seed;
    } else if (attempt == 1) {
      for (std::size_t i = 0; i < n; ++i) {
        q0[i] = 0.5 * (joints_[i].lower + joints_[i].upper);
      }
    } else {
      for (std::size_t i = 0; i < n; ++i) {
        q0[i] = joints_[i].lower + unit(rng) * (joints_[i].upper - joints_[i].lower);
      }
    }
    IkResult r = solveFrom(target, q0, opt);
    r.restarts_used = attempt;
    if (r.success) {return r;}
    if (score(r) < score(best)) {best = r;}
  }
  best.success = false;
  return best;
}

void ChainKinematics::collectSolutions(
  const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
  const IkOptions & opt, int num_seeds, std::mt19937 & rng,
  std::vector<IkResult> & out) const
{
  const std::size_t n = joints_.size();
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  constexpr double kMinSeparation = 0.25;  // rad, beda minimal antar solusi (norma tak hingga)

  for (int k = 0; k < num_seeds; ++k) {
    Eigen::VectorXd q0(n);
    if (k == 0) {
      q0 = seed;
    } else {
      for (std::size_t i = 0; i < n; ++i) {
        q0[i] = joints_[i].lower + unit(rng) * (joints_[i].upper - joints_[i].lower);
      }
    }
    IkResult r = solveFrom(target, q0, opt);
    if (!r.success) {continue;}
    bool duplicate = false;
    for (const auto & s : out) {
      if ((s.q - r.q).cwiseAbs().maxCoeff() < kMinSeparation) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate) {out.push_back(r);}
  }
}

std::vector<IkResult> ChainKinematics::inverseAll(
  const Eigen::Vector3d & target, const Eigen::VectorXd & seed,
  const IkOptions & opt, std::size_t max_solutions) const
{
  if (static_cast<std::size_t>(seed.size()) != joints_.size()) {
    throw std::invalid_argument("inverseAll(): ukuran seed tidak sama dengan jumlah sendi");
  }
  if (opt.seeds < 1 || opt.seeds_per_yaw < 1) {
    throw std::invalid_argument("inverseAll(): jumlah seed harus minimal 1");
  }
  std::mt19937 rng(opt.random_seed);
  std::vector<IkResult> out;

  if (opt.mode == IkMode::kToolDown) {
    // Yaw gripper bebas = satu derajat kebebasan sisa. Enumerasi tiap 45 derajat
    // agar pilihan solusi berbeda secara berarti (yaw + cabang siku/pergelangan).
    for (int k = 0; k < 8; ++k) {
      IkOptions o = opt;
      o.mode = IkMode::kFullPose;
      o.target_rotation = toolDownRotation(k * kPi / 4.0);
      collectSolutions(target, seed, o, opt.seeds_per_yaw, rng, out);
    }
  } else {
    collectSolutions(target, seed, opt, opt.seeds, rng, out);
  }

  std::sort(
    out.begin(), out.end(), [&](const IkResult & a, const IkResult & b) {
      return (a.q - seed).norm() < (b.q - seed).norm();
    });
  if (out.size() > max_solutions) {out.resize(max_solutions);}
  for (auto & r : out) {
    // Untuk mode kToolDown, laporkan galat sebagai kemiringan sumbu gripper.
    if (opt.mode == IkMode::kToolDown) {
      const Eigen::Isometry3d T = forward(r.q);
      r.orientation_error = std::acos(std::clamp(-T.linear()(2, 2), -1.0, 1.0));
    }
  }
  return out;
}

}  // namespace manipulator_kinematics
