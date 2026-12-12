#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <cmath>
#include <stdexcept>

namespace jaco_vla
{
using Vector3 = Eigen::Vector3d;
using Matrix3 = Eigen::Matrix3d;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

// Fixed-impedance OSC_POSE from robosuite 1.4.1 (see NOTICE), following
// Khatib, IEEE J. Robotics and Automation 3(1), 1987, doi:10.1109/JRA.1987.1087068.
// Poses, rotations and [linear; angular] Jacobian rows share a Cartesian frame.
class OscController
{
public:
  OscController(double kp, double damping_ratio, bool uncouple)
  : kp_(kp), kd_(2 * std::sqrt(kp) * damping_ratio), uncouple_(uncouple)
  {
    if (!std::isfinite(kp_) || kp_ <= 0 || !std::isfinite(kd_) || kd_ < 0) {
      throw std::invalid_argument("Invalid OSC impedance gains");
    }
  }

  // Initialize the held end-effector pose and the null-space posture (radians).
  void reset(const Vector3 & position, const Matrix3 & orientation, const Vector6 & joint_positions)
  {
    set_absolute_goal(position, orientation);
    initial_joints_ = joint_positions;
  }

  // Apply one already-scaled [metres; axis-angle radians] delta at the measured pose.
  // The reference retains its previous orientation target for zero rotation actions.
  void set_goal(const Vector3 & position, const Matrix3 & orientation, const Vector6 & delta)
  {
    goal_position_ = position + delta.head<3>();
    const Vector3 rotation = delta.tail<3>();
    const double angle = rotation.stableNorm();
    if (angle > 0) {
      goal_orientation_ = Eigen::AngleAxisd(angle, rotation / angle) * orientation;
    }
  }

  void set_absolute_goal(const Vector3 & position, const Matrix3 & orientation)
  {
    goal_position_ = position;
    goal_orientation_ = orientation;
  }

  // Return six generalized torques (Nm) from current joint state (rad, rad/s),
  // joint-space inertia (kg m^2), site Jacobian, and supplied bias torques (Nm).
  Vector6 torques(
    const Vector3 & position, const Matrix3 & orientation, const Matrix6 & jacobian,
    const Matrix6 & mass_matrix, const Vector6 & joint_positions, const Vector6 & joint_velocities,
    const Vector6 & bias) const
  {
    Vector6 pose_error;
    pose_error.head<3>() = goal_position_ - position;
    pose_error.tail<3>() = 0.5 * (orientation.col(0).cross(goal_orientation_.col(0)) +
                                  orientation.col(1).cross(goal_orientation_.col(1)) +
                                  orientation.col(2).cross(goal_orientation_.col(2)));
    const Vector6 desired = kp_ * pose_error - kd_ * jacobian * joint_velocities;

    const Eigen::LLT<Matrix6> inertia(mass_matrix);
    if (inertia.info() != Eigen::Success) {
      throw std::runtime_error("OSC joint-space inertia is not positive definite");
    }
    const Matrix6 mass_inverse_jt = inertia.solve(jacobian.transpose());
    const Matrix6 task_inverse = jacobian * mass_inverse_jt;
    const Matrix6 task_mass = pseudo_inverse<6>(task_inverse);
    Vector6 wrench;
    if (uncouple_) {
      wrench.head<3>() = pseudo_inverse<3>(task_inverse.topLeftCorner<3, 3>()) * desired.head<3>();
      wrench.tail<3>() =
        pseudo_inverse<3>(task_inverse.bottomRightCorner<3, 3>()) * desired.tail<3>();
    } else {
      wrench = task_mass * desired;
    }

    const Matrix6 nullspace = Matrix6::Identity() - mass_inverse_jt * task_mass * jacobian;
    constexpr double null_kp = 10;
    const Vector6 posture =
      null_kp * (initial_joints_ - joint_positions) - 2 * std::sqrt(null_kp) * joint_velocities;
    return jacobian.transpose() * wrench + bias + nullspace.transpose() * mass_matrix * posture;
  }

private:
  template <int Size>
  static Eigen::Matrix<double, Size, Size> pseudo_inverse(
    const Eigen::Matrix<double, Size, Size> & matrix)
  {
    const Eigen::JacobiSVD<Eigen::Matrix<double, Size, Size>> svd(
      matrix, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto & singular_values = svd.singularValues();
    const double cutoff = 1e-15 * singular_values(0);  // NumPy pinv default rcond.
    Eigen::Matrix<double, Size, 1> inverse;
    for (int i = 0; i < Size; ++i) {
      inverse(i) = singular_values(i) > cutoff ? 1.0 / singular_values(i) : 0.0;
    }
    return svd.matrixV() * inverse.asDiagonal() * svd.matrixU().transpose();
  }

  double kp_, kd_;
  bool uncouple_;
  Vector3 goal_position_ = Vector3::Zero();
  Matrix3 goal_orientation_ = Matrix3::Identity();
  Vector6 initial_joints_ = Vector6::Zero();
};
}  // namespace jaco_vla
