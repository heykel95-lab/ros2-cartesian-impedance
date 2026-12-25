#pragma once

#include "cartesian_impedance/model.hpp"

namespace cartesian_impedance
{
struct Gains
{
  Vector6 stiffness = (Vector6() << 400, 400, 400, 20, 20, 20).finished();  // N/m, Nm/rad
  double damping_ratio = 1.0;
  double nullspace_damping = 2.0;  // Nm s/rad
};

/// Projects joint torques so that they produce no static wrench at the flange.
inline Eigen::Matrix<double, 7, 7> nullspace_projector(const Matrix67 & jacobian)
{
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(
    jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
  Eigen::Matrix<double, 7, 7> projector = Eigen::Matrix<double, 7, 7>::Identity();
  for (int i = 0; i < 6; ++i) {
    if (svd.singularValues()[i] > 1e-3) {
      projector -= svd.matrixV().col(i) * svd.matrixV().col(i).transpose();
    }
  }
  return projector;
}

/// Critical damping per task axis from the operational-space inertia: d = 2 zeta sqrt(m k).
inline Vector6 task_damping(const Matrix67 & jacobian, const Gains & gains)
{
  Eigen::Matrix<double, 6, 6> inverse_inertia =
    jacobian * joint_inertia().cwiseInverse().asDiagonal() * jacobian.transpose();
  inverse_inertia.diagonal().array() += 1e-6;  // keeps the inverse finite near singularities
  const Vector6 mass = inverse_inertia.inverse().diagonal();
  return 2 * gains.damping_ratio * (mass.array() * gains.stiffness.array()).sqrt();
}

inline Vector7 impedance_torque(
  const Vector7 & q, const Vector7 & dq, const Eigen::Isometry3d & target, const Gains & gains)
{
  const Kinematics k = kinematics(q);
  Vector6 error;
  error.head<3>() = target.translation() - k.pose.translation();
  const Eigen::AngleAxisd rotation(
    Eigen::Matrix3d(target.linear() * k.pose.linear().transpose()));
  error.tail<3>() = rotation.angle() * rotation.axis();

  const Vector6 velocity = k.jacobian * dq;
  const Vector6 wrench = gains.stiffness.cwiseProduct(error) -
    task_damping(k.jacobian, gains).cwiseProduct(velocity);
  return k.jacobian.transpose() * wrench -
         nullspace_projector(k.jacobian) * (gains.nullspace_damping * dq);
}
}  // namespace cartesian_impedance
