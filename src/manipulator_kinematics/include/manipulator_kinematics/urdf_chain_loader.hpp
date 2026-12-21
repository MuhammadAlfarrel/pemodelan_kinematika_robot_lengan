#pragma once

#include <memory>
#include <string>

#include "manipulator_kinematics/chain_kinematics.hpp"

namespace manipulator_kinematics
{

/// Membangun ChainKinematics dari string URDF: rantai dari `root_link` sampai
/// `tip_link`. Fixed joint digabung ke transformasi sendi berikutnya.
/// Mengembalikan nullptr dan mengisi `error` jika gagal.
std::unique_ptr<ChainKinematics> buildChainFromUrdf(
  const std::string & urdf_xml, const std::string & root_link,
  const std::string & tip_link, std::string * error);

}  // namespace manipulator_kinematics
