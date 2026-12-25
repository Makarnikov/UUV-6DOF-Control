#include "uuv_control/stabilization.hpp"

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

namespace
{
using namespace uuv_control;

const double radians = std::acos(-1.0) / 180;
const ThrusterAllocator allocator(
  reference_configuration(), {true, true, true, true, true, true, true, true});
const ThrusterForces limit = ThrusterForces::Constant(2);
const StabilizationGains gains{13, 4, 18, -4.905, {4, 4, 1}, {1.2, 1.2, 0.5},
  {8, 8}, {4, 4}};
const Eigen::Vector3d zero = Eigen::Vector3d::Zero();

TEST(StabilizationTest, MatchesPythonFirstStep)
{
  StabilizationController controller(gains);
  const MotionState state{1, radians * Eigen::Vector3d(25, -20, -30), zero, zero};
  const MotionReference reference{2, {0, 0, 45 * radians}, {0.4, -0.2}};
  const auto result = controller.step(state, reference, allocator, -limit, limit, 0.02);
  // From stabilization_example(planar_reference=(0.4, -0.2)).
  const auto expected = (ThrusterForces() << 0.140959351130880, 1.158231643946256,
    0.236863425166813, 1.062327569910323, 1.209799060082497, -0.215945353261467,
    1.006146293178969, -2).finished();
  EXPECT_TRUE(result.forces.isApprox(expected, 1e-12));
}

TEST(StabilizationTest, FreezesDepthIntegralWhenSaturated)
{
  StabilizationController controller(gains);
  const MotionState state{1, zero, zero, zero};
  const MotionReference descent{3, zero, {0, 0}};
  for (int step = 0; step < 100; ++step) {
    const auto result = controller.step(state, descent, allocator, -limit, limit, 0.02);
    EXPECT_NEAR(result.achieved[2], 8, 1e-12);
  }
  const MotionReference hover{1, zero, {0, 0}};
  const auto result = controller.step(state, hover, allocator, -limit, limit, 0.02);
  EXPECT_NEAR(result.achieved[2], -4.905, 1e-12);
}

TEST(StabilizationTest, WrapsYawAndRejectsSingularPitch)
{
  StabilizationController controller(gains);
  MotionState state{2, {0, 0, 179 * radians}, zero, zero};
  const MotionReference target{2, {0, 0, -179 * radians}, {0, 0}};
  const auto result = controller.step(state, target, allocator, -limit, limit, 0.02);
  EXPECT_NEAR(result.achieved[5], 2 * radians, 1e-12);
  state.angles.y() = 90 * radians;
  EXPECT_THROW(controller.step(state, target, allocator, -limit, limit, 0.02),
    std::invalid_argument);
}
}  // namespace
