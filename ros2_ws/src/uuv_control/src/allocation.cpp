#include "uuv_control/allocation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <Eigen/SVD>

namespace uuv_control
{

Configuration reference_configuration()
{
  const double diagonal = 1.0 / std::sqrt(2.0);
  const std::array<Eigen::Vector3d, 8> positions{{
    {0.1355, 0.10, 0}, {0.1355, -0.10, 0}, {-0.1475, 0.10, 0}, {-0.1475, -0.10, 0},
    {0.12, 0.218, -0.067}, {0.12, -0.218, -0.067},
    {-0.12, 0.218, -0.067}, {-0.12, -0.218, -0.067}
  }};
  const std::array<Eigen::Vector3d, 8> directions{{
    {diagonal, -diagonal, 0}, {diagonal, diagonal, 0},
    {-diagonal, -diagonal, 0}, {-diagonal, diagonal, 0},
    {0, 0, -1}, {0, 0, -1}, {0, 0, -1}, {0, 0, -1}
  }};
  Configuration configuration;
  for (std::size_t channel = 0; channel < positions.size(); ++channel) {
    configuration.col(channel).head<3>() = directions[channel];
    configuration.col(channel).tail<3>() = positions[channel].cross(directions[channel]);
  }
  return configuration;
}

ThrusterAllocator::ThrusterAllocator(Configuration configuration, Availability available)
: configuration_(configuration), inverse_(Eigen::Matrix<double, 8, 6>::Zero())
{
  if (!configuration_.allFinite()) {
    throw std::invalid_argument("Configuration matrix must be finite");
  }
  std::vector<Eigen::Index> channels;
  for (std::size_t channel = 0; channel < available.size(); ++channel) {
    if (available[channel]) {
      channels.push_back(channel);
    }
  }
  if (channels.size() < 6) {
    throw std::invalid_argument("Full wrench authority is required");
  }
  Eigen::MatrixXd active(6, channels.size());
  for (std::size_t index = 0; index < channels.size(); ++index) {
    active.col(index) = configuration_.col(channels[index]);
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(active, Eigen::ComputeThinU | Eigen::ComputeThinV);
  if (svd.rank() != 6) {
    throw std::invalid_argument("Full wrench authority is required");
  }
  const Eigen::MatrixXd pseudoinverse = svd.solve(Eigen::Matrix<double, 6, 6>::Identity());
  for (std::size_t index = 0; index < channels.size(); ++index) {
    inverse_.row(channels[index]) = pseudoinverse.row(index);
  }
}

Allocation ThrusterAllocator::allocate(
  const Wrench & desired, const ThrusterForces & lower, const ThrusterForces & upper) const
{
  if (!desired.allFinite() || !lower.allFinite() || !upper.allFinite() ||
    (lower.array() > 0).any() || (upper.array() < 0).any())
  {
    throw std::invalid_argument("Expected a finite wrench and bounds containing zero");
  }

  ThrusterForces forces = inverse_ * desired;
  double scale = 1;
  for (Eigen::Index channel = 0; channel < forces.size(); ++channel) {
    if (forces[channel] > upper[channel]) {
      scale = std::min(scale, upper[channel] / forces[channel]);
    } else if (forces[channel] < lower[channel]) {
      scale = std::min(scale, lower[channel] / forces[channel]);
    }
  }
  forces *= scale;
  return {forces, configuration_ * forces, scale};
}

}  // namespace uuv_control
