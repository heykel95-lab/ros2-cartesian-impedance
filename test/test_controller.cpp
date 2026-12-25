#include <gtest/gtest.h>

#include "cartesian_impedance/controller.hpp"

using namespace cartesian_impedance;  // NOLINT

namespace
{
double nullspace_motion(double damping)
{
  ArmSimulation arm;
  const Eigen::Isometry3d hold = kinematics(arm.q).pose;
  Gains gains;
  gains.nullspace_damping = damping;
  arm.dq = nullspace_projector(kinematics(arm.q).jacobian) * Vector7::Constant(0.3);
  double travelled = 0;
  for (int i = 0; i < 1000; ++i) {
    arm.step(impedance_torque(arm.q, arm.dq, hold, gains), 0.001);
    travelled += (nullspace_projector(kinematics(arm.q).jacobian) * arm.dq).norm() * 0.001;
  }
  return travelled;
}
}  // namespace

TEST(Kinematics, KnownPoseAtZero)
{
  const Eigen::Vector3d p = kinematics(Vector7::Zero()).pose.translation();
  EXPECT_NEAR(p.x(), 0.088, 1e-9);
  EXPECT_NEAR(p.y(), 0.0, 1e-9);
  EXPECT_NEAR(p.z(), 0.333 + 0.316 + 0.384 - 0.107, 1e-9);
}

TEST(Kinematics, JacobianMatchesFiniteDifferences)
{
  const Vector7 q = (Vector7() << 0.1, -0.6, 0.2, -2.1, 0.3, 1.7, 0.5).finished();
  const Kinematics k = kinematics(q);
  const double h = 1e-6;
  for (int i = 0; i < 7; ++i) {
    Vector7 moved = q;
    moved[i] += h;
    const Eigen::Isometry3d next = kinematics(moved).pose;
    const Eigen::Vector3d linear = (next.translation() - k.pose.translation()) / h;
    const Eigen::Matrix3d skew =
      (next.linear() - k.pose.linear()) / h * k.pose.linear().transpose();
    const Eigen::Vector3d angular(skew(2, 1), skew(0, 2), skew(1, 0));
    EXPECT_LT((linear - k.jacobian.col(i).head<3>()).norm(), 1e-5);
    EXPECT_LT((angular - k.jacobian.col(i).tail<3>()).norm(), 1e-5);
  }
}

TEST(Controller, NullspaceTorqueProducesNoWrench)
{
  const Matrix67 j = kinematics(ArmSimulation().q).jacobian;
  const Vector7 torque = nullspace_projector(j) * Vector7::Ones();
  const Vector6 wrench = j.transpose().colPivHouseholderQr().solve(torque);
  EXPECT_GT(torque.norm(), 0.01);
  EXPECT_LT(wrench.norm(), 1e-9);
}

TEST(Controller, ReachesTargetInFreeSpace)
{
  ArmSimulation arm;
  Eigen::Isometry3d target = kinematics(arm.q).pose;
  target.translation() += Eigen::Vector3d(0.05, 0.05, -0.05);
  for (int i = 0; i < 4000; ++i) {
    arm.step(impedance_torque(arm.q, arm.dq, target, Gains()), 0.001);
  }
  const Eigen::Isometry3d pose = kinematics(arm.q).pose;
  EXPECT_LT((pose.translation() - target.translation()).norm(), 1e-3);
  EXPECT_LT(Eigen::AngleAxisd(pose.linear().transpose() * target.linear()).angle(), 1e-2);
}

TEST(Controller, ContactForceMatchesTheSpringsInSeries)
{
  ArmSimulation arm;
  Eigen::Isometry3d target = kinematics(arm.q).pose;
  arm.surface_z = target.translation().z() - 0.02;
  target.translation().z() -= 0.05;  // 30 mm below the surface
  const Gains gains;
  for (int i = 0; i < 5000; ++i) {
    arm.step(impedance_torque(arm.q, arm.dq, target, gains), 0.001);
  }
  const double k = gains.stiffness[2], s = arm.surface_stiffness;
  EXPECT_NEAR(arm.contact_force, 0.03 * k * s / (k + s), 0.2);
}

TEST(Controller, NullspaceDampingReducesNullspaceMotion)
{
  EXPECT_LT(nullspace_motion(2.0), 0.7 * nullspace_motion(0.0));
}
