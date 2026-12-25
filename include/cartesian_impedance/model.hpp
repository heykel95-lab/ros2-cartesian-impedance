#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>

namespace cartesian_impedance
{
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Vector7 = Eigen::Matrix<double, 7, 1>;
using Matrix67 = Eigen::Matrix<double, 6, 7>;

struct Kinematics
{
  Eigen::Isometry3d pose;  // flange in the base frame
  Matrix67 jacobian;       // geometric Jacobian, linear part first, base frame
};

/// Forward kinematics and Jacobian of the 7-axis Franka arm (modified DH parameters, Craig).
inline Kinematics kinematics(const Vector7 & q)
{
  constexpr double h = M_PI / 2;
  constexpr std::array<double, 7> a{0, 0, 0, 0.0825, -0.0825, 0, 0.088};
  constexpr std::array<double, 7> d{0.333, 0, 0.316, 0, 0.384, 0, 0};
  constexpr std::array<double, 7> alpha{0, -h, h, h, -h, h, h};
  constexpr double flange = 0.107;

  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  std::array<Eigen::Vector3d, 7> axis, origin;
  for (int i = 0; i < 7; ++i) {
    t = t * Eigen::AngleAxisd(alpha[i], Eigen::Vector3d::UnitX()) *
      Eigen::Translation3d(a[i], 0, 0) * Eigen::AngleAxisd(q[i], Eigen::Vector3d::UnitZ()) *
      Eigen::Translation3d(0, 0, d[i]);
    axis[i] = t.linear().col(2);
    origin[i] = t.translation();
  }
  Kinematics k;
  k.pose = t * Eigen::Translation3d(0, 0, flange);
  for (int i = 0; i < 7; ++i) {
    k.jacobian.block<3, 1>(0, i) = axis[i].cross(k.pose.translation() - origin[i]);
    k.jacobian.block<3, 1>(3, i) = axis[i];
  }
  return k;
}

/// Simplified joint inertia (constant, diagonal). Not the identified inertia of the real robot.
inline Vector7 joint_inertia()
{
  return (Vector7() << 0.8, 0.8, 0.6, 0.6, 0.2, 0.2, 0.1).finished();
}

/// Joint-space simulation. Gravity and Coriolis torques are assumed to be compensated.
class ArmSimulation
{
public:
  Vector7 q = (Vector7() << 0, -M_PI / 4, 0, -3 * M_PI / 4, 0, M_PI / 2, M_PI / 4).finished();
  Vector7 dq = Vector7::Zero();
  double surface_z = -1.0;           // height of a horizontal, frictionless surface [m]
  double surface_stiffness = 5000;   // [N/m]
  double surface_damping = 50;       // [N s/m]
  double contact_force = 0;          // [N], pushes upwards

  void step(const Vector7 & torque, double dt)
  {
    const Kinematics k = kinematics(q);
    const double depth = surface_z - k.pose.translation().z();
    const double dz = k.jacobian.row(2) * dq;
    contact_force = depth > 0 ?
      std::max(0.0, surface_stiffness * depth - surface_damping * dz) : 0.0;
    const Vector7 total = torque + k.jacobian.row(2).transpose() * contact_force;
    dq += dt * total.cwiseQuotient(joint_inertia());
    q += dt * dq;
  }
};
}  // namespace cartesian_impedance
