#include "manipulator_kinematics/urdf_chain_loader.hpp"

#include <algorithm>
#include <vector>

#include "urdf/model.h"

namespace manipulator_kinematics
{

namespace
{

Eigen::Isometry3d toIsometry(const urdf::Pose & p)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  double x, y, z, w;
  p.rotation.getQuaternion(x, y, z, w);
  T.linear() = Eigen::Quaterniond(w, x, y, z).normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  return T;
}

void setError(std::string * error, const std::string & msg)
{
  if (error) {*error = msg;}
}

}  // namespace

std::unique_ptr<ChainKinematics> buildChainFromUrdf(
  const std::string & urdf_xml, const std::string & root_link,
  const std::string & tip_link, std::string * error)
{
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    setError(error, "URDF gagal di-parse");
    return nullptr;
  }

  urdf::LinkConstSharedPtr link = model.getLink(tip_link);
  if (!link) {
    setError(error, "tip_link '" + tip_link + "' tidak ada di URDF");
    return nullptr;
  }

  // Telusuri dari ujung ke akar.
  std::vector<urdf::JointConstSharedPtr> path;
  while (link && link->name != root_link) {
    urdf::JointConstSharedPtr joint = link->parent_joint;
    if (!joint) {
      setError(error, "link '" + link->name + "' tidak punya parent joint sebelum mencapai root_link");
      return nullptr;
    }
    path.push_back(joint);
    link = model.getLink(joint->parent_link_name);
  }
  if (!link) {
    setError(error, "root_link '" + root_link + "' tidak ditemukan di atas tip_link");
    return nullptr;
  }
  std::reverse(path.begin(), path.end());

  std::vector<JointSpec> specs;
  Eigen::Isometry3d pending = Eigen::Isometry3d::Identity();
  for (const auto & joint : path) {
    pending = pending * toIsometry(joint->parent_to_joint_origin_transform);
    if (joint->type == urdf::Joint::FIXED) {
      continue;
    }
    if (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS) {
      setError(error, "sendi '" + joint->name + "' bukan revolute/continuous/fixed");
      return nullptr;
    }
    JointSpec s;
    s.name = joint->name;
    s.origin = pending;
    s.axis = Eigen::Vector3d(joint->axis.x, joint->axis.y, joint->axis.z);
    if (joint->type == urdf::Joint::REVOLUTE && joint->limits) {
      s.lower = joint->limits->lower;
      s.upper = joint->limits->upper;
    }
    specs.push_back(s);
    pending = Eigen::Isometry3d::Identity();
  }
  if (specs.empty()) {
    setError(error, "tidak ada sendi bergerak antara root_link dan tip_link");
    return nullptr;
  }
  return std::make_unique<ChainKinematics>(specs, pending);
}

}  // namespace manipulator_kinematics
