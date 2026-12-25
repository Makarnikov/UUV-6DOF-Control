#include "uuv_control/allocation.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace
{
using namespace uuv_control;
constexpr Availability all_available{true, true, true, true, true, true, true, true};
const auto broad_limit = ThrusterForces::Constant(100);

TEST(AllocationTest, PureSurgeMatchesAnalyticalAndPythonResults)
{
  const ThrusterAllocator allocator(reference_configuration(), all_available);
  const auto desired = (Wrench() << 20, 0, 0, 0, 0, 0).finished();
  const auto result = allocator.allocate(desired, -broad_limit, broad_limit);
  const auto expected = (ThrusterForces() << 5 * std::sqrt(2.0), 5 * std::sqrt(2.0),
    -5 * std::sqrt(2.0), -5 * std::sqrt(2.0), 0, 0, 0, 0).finished();
  EXPECT_TRUE(result.forces.isApprox(expected, 1e-12));
  EXPECT_TRUE(result.achieved.isApprox(desired, 1e-12));
}

TEST(AllocationTest, BoundsScaleWrenchUniformly)
{
  const ThrusterAllocator allocator(reference_configuration(), all_available);
  const auto desired = (Wrench() << 3, -4, 17, 0.1, -0.5, 0.2).finished();
  const auto result = allocator.allocate(
    desired, ThrusterForces::Constant(-2), ThrusterForces::Constant(3));
  EXPECT_GE(result.forces.minCoeff(), -2 - 1e-12);
  EXPECT_LE(result.forces.maxCoeff(), 3 + 1e-12);
  EXPECT_GT(result.scale, 0);
  EXPECT_LT(result.scale, 1);
  EXPECT_TRUE(result.achieved.isApprox(result.scale * desired, 1e-12));
}

TEST(AllocationTest, ReallocatesAfterEachSingleChannelLoss)
{
  const auto desired = (Wrench() << 0.3, -0.2, 0.5, 0.03, -0.01, 0.02).finished();
  for (std::size_t channel = 0; channel < all_available.size(); ++channel) {
    SCOPED_TRACE(channel);
    auto available = all_available;
    available[channel] = false;
    const ThrusterAllocator allocator(reference_configuration(), available);
    const auto result = allocator.allocate(desired, -broad_limit, broad_limit);
    EXPECT_EQ(result.forces[channel], 0);
    EXPECT_TRUE(result.achieved.isApprox(desired, 1e-12));
  }
}

TEST(AllocationTest, RejectsRankLossAndInvalidWrench)
{
  const auto B = reference_configuration();
  EXPECT_THROW(ThrusterAllocator(B, Availability{}), std::invalid_argument);
  const ThrusterAllocator allocator(B, all_available);
  auto desired = Wrench::Zero().eval();
  desired[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(allocator.allocate(desired, -broad_limit, broad_limit), std::invalid_argument);
}
}  // namespace
