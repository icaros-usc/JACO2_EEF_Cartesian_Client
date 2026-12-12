#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <memory>
#include <stdexcept>
#include <string>

#include "osc.hpp"

namespace jaco_vla
{
using JointState = std::array<double, 8>;
static_assert(mjVERSION_HEADER == 337, "Use the MuJoCo 3.3.7 C API");

// Evaluate the training model at measured arm and finger positions (rad) and
// velocities (rad/s). The model world is the robot base; the grip site is the TCP.
class JacoDynamics
{
public:
  explicit JacoDynamics(const std::string & path)
  {
    if (mj_version() != mjVERSION_HEADER) {
      throw std::runtime_error("MuJoCo library and header versions differ");
    }
    std::array<char, 1024> error{};
    model_.reset(mj_loadXML(path.c_str(), nullptr, error.data(), error.size()));
    if (!model_) {
      throw std::runtime_error("Cannot load OSC model " + path + ": " + error.data());
    }
    if (model_->nq != 8 || model_->nv != 8) {
      throw std::runtime_error("OSC model must contain six arm and two finger hinges");
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const std::string name = i < 6 ? "j2n6s200_joint_" + std::to_string(i + 1)
                                     : (i == 6 ? "joint_thumb" : "joint_index");
      const int joint_id = mj_name2id(model_.get(), mjOBJ_JOINT, name.c_str());
      if (joint_id < 0 || model_->jnt_type[joint_id] != mjJNT_HINGE) {
        throw std::runtime_error("Missing OSC model hinge " + name);
      }
      joints_[i] = {model_->jnt_qposadr[joint_id], model_->jnt_dofadr[joint_id]};
    }
    site_id_ = mj_name2id(model_.get(), mjOBJ_SITE, "grip_site");
    if (site_id_ < 0) {
      throw std::runtime_error("OSC model is missing grip_site");
    }
    data_.reset(mj_makeData(model_.get()));
    if (!data_) {
      throw std::runtime_error("Cannot allocate OSC model state");
    }
  }

  // Mock initial joint positions, in SDK actuator and finger order.
  JointState home() const
  {
    const int key_id = mj_name2id(model_.get(), mjOBJ_KEY, "home");
    if (key_id < 0) {
      throw std::runtime_error("OSC model is missing its mock home keyframe");
    }
    JointState positions{};
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      positions[i] = model_->key_qpos[key_id * model_->nq + joints_[i].position];
    }
    return positions;
  }

  void update(
    const JointState & positions, const JointState & velocities, const Vector3 & tool_offset,
    const Matrix3 & tool_rotation)
  {
    // RNE with zero velocity gives the gravity term that Kinova already supplies.
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      data_->qpos[joints_[i].position] = positions[i];
      data_->qvel[joints_[i].velocity] = 0;
    }
    mj_fwdPosition(model_.get(), data_.get());
    mj_fwdVelocity(model_.get(), data_.get());
    for (std::size_t i = 0; i < 6; ++i) {
      gravity(i) = data_->qfrc_bias[joints_[i].velocity];
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      data_->qvel[joints_[i].velocity] = velocities[i];
    }
    mj_fwdVelocity(model_.get(), data_.get());

    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> site_rotation(
      data_->site_xmat + 9 * site_id_);
    position =
      Eigen::Map<const Vector3>(data_->site_xpos + 3 * site_id_) + site_rotation * tool_offset;
    orientation = site_rotation * tool_rotation;
    Eigen::Matrix<double, 3, 8, Eigen::RowMajor> linear, angular;
    mj_jac(
      model_.get(), data_.get(), linear.data(), angular.data(), position.data(),
      model_->site_bodyid[site_id_]);
    Eigen::Matrix<double, 8, 8, Eigen::RowMajor> inertia;
    mj_fullM(model_.get(), inertia.data(), data_->qM);
    for (std::size_t i = 0; i < 6; ++i) {
      const int dof = joints_[i].velocity;
      jacobian.col(i).head<3>() = linear.col(dof);
      jacobian.col(i).tail<3>() = angular.col(dof);
      bias(i) = data_->qfrc_bias[dof];
      for (std::size_t j = 0; j < 6; ++j) {
        mass(i, j) = inertia(dof, joints_[j].velocity);
      }
    }
  }

  // Mock only: advance the arm by one feedback period under nominal total torque.
  // Finger motion is integrated separately by the same position-mode state machine.
  void step_mock(
    const Vector6 & torque, double period_s, JointState & positions, JointState & velocities)
  {
    model_->opt.timestep = period_s;
    for (std::size_t i = 0; i < 6; ++i) {
      data_->qfrc_applied[joints_[i].velocity] = torque(i);
    }
    mj_step(model_.get(), data_.get());
    for (std::size_t i = 0; i < 6; ++i) {
      positions[i] = data_->qpos[joints_[i].position];
      velocities[i] = data_->qvel[joints_[i].velocity];
    }
  }

  Vector3 position;
  Matrix3 orientation;
  Matrix6 jacobian, mass;
  Vector6 bias, gravity;

private:
  struct JointAddress
  {
    int position;
    int velocity;
  };
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  std::array<JointAddress, 8> joints_{};
  int site_id_ = -1;
};
}  // namespace jaco_vla
