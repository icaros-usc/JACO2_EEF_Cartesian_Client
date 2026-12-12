// ROS Cartesian goals with local joint-torque execution through the Gen2 SDK.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <jaco_vla_interfaces/action/cartesian_move.hpp>
#include <memory>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "dynamics.hpp"
#include "kinova_session.hpp"

namespace jaco_vla
{
using CartesianMove = jaco_vla_interfaces::action::CartesianMove;
using GoalHandle = rclcpp_action::ServerGoalHandle<CartesianMove>;
constexpr char BASE_FRAME[] = "j2n6s200_link_base";
constexpr double CONTROL_PERIOD_S = 0.005;
constexpr double MAX_FEEDBACK_GAP_S = 0.05;
constexpr double DEGREES_TO_RADIANS = M_PI / 180.0;
constexpr double FINGER_TICKS_PER_RADIAN = 6800.0 / (80.0 * DEGREES_TO_RADIANS);
constexpr double FINGER_TOLERANCE_TICKS = 20.0;

static double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

static std::array<double, 6> arm_actuators(const AngularPosition & sample)
{
  const auto & a = sample.Actuators;
  return {a.Actuator1, a.Actuator2, a.Actuator3, a.Actuator4, a.Actuator5, a.Actuator6};
}

class CartesianDriver : public rclcpp::Node
{
public:
  CartesianDriver()
  : Node("jaco_cartesian"),
    dynamics_(parameter<std::string>("osc_model")),
    osc_(positive("osc_kp"), positive("osc_damping_ratio"), parameter<bool>("osc_uncouple_pos_ori"))
  {
    const auto sim = parameter<std::string>("sim");
    if (sim != "mock" && sim != "real") {
      throw std::runtime_error("sim must be mock or real");
    }
    use_real_hardware_ = sim == "real";
    action_duration_s_ = positive("action_duration_s");
    finger_motion_s_ = positive("finger_motion_s");
    watchdog_s_ = positive("command_watchdog_s");
    max_joint_speed_ = positive("max_joint_speed_rad_s");
    velocity_scale_ = positive("kinova_velocity_scale");
    const auto limits = vector_parameter("joint_torque_limits_nm", 6);
    for (std::size_t i = 0; i < torque_limits_.size(); ++i) {
      if (limits[i] <= 0) {
        throw std::runtime_error("joint_torque_limits_nm values must be positive");
      }
      torque_limits_[i] = limits[i];
    }

    const auto offset = vector_parameter("tool_translation", 3);
    tool_offset_ = Eigen::Map<const Vector3>(offset.data());
    const auto rotation = vector_parameter("tool_rotation", 4);
    tool_rotation_ = rotation_matrix(rotation[0], rotation[1], rotation[2], rotation[3]);
    if (use_real_hardware_) {
      sdk_.open();
    } else {
      joint_positions_ = dynamics_.home();
    }

    pose_publisher_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", rclcpp::SensorDataQoS());
    joint_publisher_ =
      create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS());
    heartbeat_sub_ = create_subscription<std_msgs::msg::Empty>(
      "~/heartbeat", 10,
      [this](std_msgs::msg::Empty::ConstSharedPtr) { last_heartbeat_at_ = steady_seconds(); });
    stop_service_ = create_service<std_srvs::srv::Trigger>(
      "~/stop", [this](
                  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                  std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        abort("Operator stop. Restart the driver to run again");
        response->success = fault_.find("stop failed:") == std::string::npos;
        response->message = fault_;
      });
    action_ = rclcpp_action::create_server<CartesianMove>(
      this, "~/move",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const CartesianMove::Goal> goal) {
        try {
          if (goal_reserved_) {
            throw std::runtime_error("A Cartesian goal is already active");
          }
          validate_goal(*goal);
          goal_reserved_ = true;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        } catch (const std::exception & error) {
          RCLCPP_WARN(get_logger(), "Rejected OSC goal: %s", error.what());
          return rclcpp_action::GoalResponse::REJECT;
        }
      },
      [](std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<GoalHandle> handle) { dispatch(handle); });
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "OSC torque endpoint ready (sim=%s)", sim.c_str());
  }

  void shutdown() { stop(); }

private:
  enum class Mode { idle, fingers, arm };

  template <typename T>
  T parameter(const std::string & name)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    try {
      return declare_parameter<T>(name, descriptor);
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      throw std::runtime_error("Missing required parameter '" + name + "' in the OSC settings");
    }
  }

  double positive(const std::string & name)
  {
    const double value = parameter<double>(name);
    if (!std::isfinite(value) || value <= 0) {
      throw std::runtime_error(name + " must be finite and positive");
    }
    return value;
  }

  static bool finite(double value) { return std::isfinite(value); }

  std::vector<double> vector_parameter(const std::string & name, std::size_t size)
  {
    const auto result = parameter<std::vector<double>>(name);
    if (result.size() != size || !std::all_of(result.begin(), result.end(), finite)) {
      throw std::runtime_error(name + " has invalid dimensions or values");
    }
    return result;
  }

  static Matrix3 rotation_matrix(double x, double y, double z, double w)
  {
    const Eigen::Quaterniond q(w, x, y, z);
    if (!std::isfinite(q.squaredNorm()) || q.squaredNorm() < 1e-12) {
      throw std::runtime_error("Invalid Cartesian quaternion");
    }
    return q.normalized().toRotationMatrix();
  }

  void validate_goal(const CartesianMove::Goal & goal)
  {
    if (!fault_.empty()) {
      throw std::runtime_error("Driver requires restart: " + fault_);
    }
    const double time = steady_seconds();
    if (time - last_feedback_at_ > MAX_FEEDBACK_GAP_S || time - last_heartbeat_at_ > watchdog_s_) {
      throw std::runtime_error("Joint feedback or client heartbeat unavailable");
    }
    if (goal.target.header.frame_id != BASE_FRAME) {
      throw std::runtime_error(std::string("Goal must use frame ") + BASE_FRAME);
    }
    const double age = (now() - rclcpp::Time(goal.target.header.stamp)).seconds();
    if (age < -0.05 || age > 0.5) {
      throw std::runtime_error("Goal timestamp stale or clock mismatch");
    }
    if (goal.pose_delta.empty()) {
      const auto & p = goal.target.pose.position;
      const auto & q = goal.target.pose.orientation;
      if (!Vector3(p.x, p.y, p.z).allFinite()) {
        throw std::runtime_error("Invalid Cartesian position");
      }
      rotation_matrix(q.x, q.y, q.z, q.w);
    } else if (
      goal.pose_delta.size() != 6 ||
      !std::all_of(goal.pose_delta.begin(), goal.pose_delta.end(), finite)) {
      throw std::runtime_error("OSC pose_delta must contain six finite numbers");
    }
    for (const double finger : goal.finger_positions) {
      if (!finite(finger) || finger < 0 || finger > 1.51) {
        throw std::runtime_error("Finger target outside [0, 1.51] radians");
      }
    }
    if (!finite(goal.timeout_s) || goal.timeout_s <= action_duration_s_ + finger_motion_s_) {
      throw std::runtime_error("Timeout must exceed action_duration_s + finger_motion_s");
    }
  }

  void dispatch(std::shared_ptr<GoalHandle> handle)
  {
    active_goal_ = handle;
    try {
      const auto & goal = *handle->get_goal();
      validate_goal(goal);
      if (mode_ == Mode::idle) {
        osc_.reset(dynamics_.position, dynamics_.orientation, arm_positions());
      }
      if (goal.pose_delta.empty()) {
        const auto & p = goal.target.pose.position;
        const auto & q = goal.target.pose.orientation;
        // Bound the steps toward an absolute startup target at the default policy scales.
        Vector3 offset = Vector3(p.x, p.y, p.z) - dynamics_.position;
        const double distance = offset.stableNorm();
        if (distance > 0.05) {
          offset *= 0.05 / distance;
        }
        const Eigen::AngleAxisd angle(
          rotation_matrix(q.x, q.y, q.z, q.w) * dynamics_.orientation.transpose());
        const Matrix3 orientation =
          Eigen::AngleAxisd(std::min(0.5, angle.angle()), angle.axis()) * dynamics_.orientation;
        osc_.set_absolute_goal(dynamics_.position + offset, orientation);
      } else {
        osc_.set_goal(
          dynamics_.position, dynamics_.orientation,
          Eigen::Map<const Vector6>(goal.pose_delta.data()));
      }

      const bool hand_target_changed =
        !has_finger_target_ ||
        std::abs(goal.finger_positions[0] - target_fingers_[0]) * FINGER_TICKS_PER_RADIAN >
          FINGER_TOLERANCE_TICKS ||
        std::abs(goal.finger_positions[1] - target_fingers_[1]) * FINGER_TICKS_PER_RADIAN >
          FINGER_TOLERANCE_TICKS;
      if (hand_target_changed) {
        target_fingers_ = goal.finger_positions;
        has_finger_target_ = true;
      }
      mode_ = !fingers_reached() && (hand_target_changed || goal.pose_delta.empty()) ? Mode::fingers
                                                                                     : Mode::arm;
      if (mode_ == Mode::fingers && use_real_hardware_) {
        sdk_.send_finger_position(
          target_fingers_[0] * FINGER_TICKS_PER_RADIAN,
          target_fingers_[1] * FINGER_TICKS_PER_RADIAN);
      }
      finger_started_at_ = steady_seconds();
      arm_started_at_ = 0;
      deadline_ = finger_started_at_ + goal.timeout_s;
    } catch (const std::exception & error) {
      abort(error.what());
    }
  }

  // Unwrap each measured joint continuously. Bias and null-space posture use the same
  // joint order and sign as the six Kinova SDK actuators and the training model.
  void read_feedback()
  {
    if (use_real_hardware_) {
      AngularPosition joints{}, speed{};
      sdk_.read_feedback(joints, speed);
      const auto angles = arm_actuators(joints);
      const auto velocities = arm_actuators(speed);
      for (std::size_t i = 0; i < angles.size(); ++i) {
        const double reference = joint_positions_[i];
        joint_positions_[i] =
          reference + std::remainder(angles[i] * DEGREES_TO_RADIANS - reference, 2 * M_PI);
        // Kinova ROS doubles the reported rate for its firmware's half-speed feedback.
        joint_velocities_[i] =
          velocity_scale_ * std::remainder(velocities[i], 360.0) * DEGREES_TO_RADIANS;
      }
      const std::array<double, 2> previous{joint_positions_[6], joint_positions_[7]};
      joint_positions_[6] = joints.Fingers.Finger1 / FINGER_TICKS_PER_RADIAN;
      joint_positions_[7] = joints.Fingers.Finger2 / FINGER_TICKS_PER_RADIAN;
      // The Kinova ROS driver does not use the SDK finger velocity fields.
      const double elapsed = steady_seconds() - last_feedback_at_;
      if (last_feedback_at_ > 0 && elapsed > 0) {
        joint_velocities_[6] = (joint_positions_[6] - previous[0]) / elapsed;
        joint_velocities_[7] = (joint_positions_[7] - previous[1]) / elapsed;
      }
    }
    if (
      !std::all_of(joint_positions_.begin(), joint_positions_.end(), finite) ||
      !std::all_of(joint_velocities_.begin(), joint_velocities_.end(), finite)) {
      throw std::runtime_error("Nonfinite joint feedback");
    }
    last_feedback_at_ = steady_seconds();
    dynamics_.update(joint_positions_, joint_velocities_, tool_offset_, tool_rotation_);
  }

  Eigen::Map<const Vector6> arm_positions() const
  {
    return Eigen::Map<const Vector6>(joint_positions_.data());
  }
  Eigen::Map<const Vector6> arm_velocities() const
  {
    return Eigen::Map<const Vector6>(joint_velocities_.data());
  }

  double finger_error_ticks(std::size_t i) const
  {
    return (target_fingers_[i] - joint_positions_[6 + i]) * FINGER_TICKS_PER_RADIAN;
  }

  bool fingers_reached() const
  {
    return std::abs(finger_error_ticks(0)) <= FINGER_TOLERANCE_TICKS &&
           std::abs(finger_error_ticks(1)) <= FINGER_TOLERANCE_TICKS;
  }

  void move_mock_fingers()
  {
    joint_velocities_.fill(0);
    for (std::size_t i = 0; i < target_fingers_.size(); ++i) {
      const double error = finger_error_ticks(i);
      if (std::abs(error) > FINGER_TOLERANCE_TICKS) {
        joint_velocities_[6 + i] = std::clamp(2 * error, -4500.0, 4500.0) / FINGER_TICKS_PER_RADIAN;
        joint_positions_[6 + i] += CONTROL_PERIOD_S * joint_velocities_[6 + i];
      }
    }
  }

  void send_arm_torques()
  {
    if (arm_velocities().cwiseAbs().maxCoeff() > max_joint_speed_) {
      throw std::runtime_error("OSC joint speed limit exceeded");
    }
    // The firmware adds gravity. Keep the reference model's Coriolis/centrifugal term.
    const Vector6 torque = osc_.torques(
      dynamics_.position, dynamics_.orientation, dynamics_.jacobian, dynamics_.mass,
      arm_positions(), arm_velocities(), dynamics_.bias - dynamics_.gravity);
    if (!torque.allFinite()) {
      throw std::runtime_error("Nonfinite OSC torques");
    }
    std::array<double, 6> command{};
    for (std::size_t i = 0; i < command.size(); ++i) {
      const double speed = joint_velocities_[i];
      const double limit = torque_limits_[i];
      // Taper torque in the direction of travel as the joint approaches its speed limit.
      const double assist =
        limit * std::clamp(2 * (1 - std::abs(speed) / max_joint_speed_), 0.0, 1.0);
      command[i] = std::clamp(torque(i), speed < 0 ? -assist : -limit, speed > 0 ? assist : limit);
    }
    if (use_real_hardware_) {
      sdk_.send_torque(command);
    } else {
      joint_velocities_[6] = joint_velocities_[7] = 0;
      dynamics_.step_mock(
        Eigen::Map<const Vector6>(command.data()) + dynamics_.gravity, CONTROL_PERIOD_S,
        joint_positions_, joint_velocities_);
    }
  }

  void stop()
  {
    mode_ = Mode::idle;
    has_finger_target_ = false;
    if (use_real_hardware_) {
      sdk_.stop();
    } else {
      joint_velocities_.fill(0);
    }
  }

  void finish(bool success, const std::string & message, bool canceled = false)
  {
    auto result = std::make_shared<CartesianMove::Result>();
    result->success = success;
    result->message = message;
    if (canceled) {
      active_goal_->canceled(result);
    } else if (success) {
      active_goal_->succeed(result);
    } else {
      active_goal_->abort(result);
    }
    active_goal_.reset();
    goal_reserved_ = false;
  }

  void abort(const std::string & reason)
  {
    fault_ = reason;
    try {
      stop();
    } catch (const std::exception & error) {
      fault_ += std::string("; stop failed: ") + error.what();
    }
    if (active_goal_) {
      const bool canceled = active_goal_->is_canceling();
      finish(false, fault_, canceled);
    }
    RCLCPP_ERROR(get_logger(), "%s", fault_.c_str());
  }

  geometry_msgs::msg::PoseStamped publish_state()
  {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now();
    pose_msg.header.frame_id = BASE_FRAME;
    const auto & p = dynamics_.position;
    const Eigen::Quaterniond q(dynamics_.orientation);
    pose_msg.pose.position.x = p.x();
    pose_msg.pose.position.y = p.y();
    pose_msg.pose.position.z = p.z();
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();
    pose_publisher_->publish(pose_msg);
    sensor_msgs::msg::JointState joint_msg;
    joint_msg.header = pose_msg.header;
    for (int i = 1; i <= 6; ++i) {
      joint_msg.name.push_back("j2n6s200_joint_" + std::to_string(i));
    }
    for (int i = 1; i <= 2; ++i) {
      joint_msg.name.push_back("j2n6s200_joint_finger_" + std::to_string(i));
    }
    joint_msg.position.assign(joint_positions_.begin(), joint_positions_.end());
    joint_msg.velocity.assign(joint_velocities_.begin(), joint_velocities_.end());
    joint_publisher_->publish(joint_msg);
    return pose_msg;
  }

  void update_motion(const geometry_msgs::msg::PoseStamped & pose_msg)
  {
    if (active_goal_ && active_goal_->is_canceling()) {
      stop();
      finish(false, "OSC control stopped and cancellation completed", true);
      return;
    }
    if (mode_ == Mode::idle) {
      return;
    }
    const double time = steady_seconds();
    if (time - last_heartbeat_at_ > watchdog_s_) {
      throw std::runtime_error("Client heartbeat timeout");
    }
    if (active_goal_ && time > deadline_) {
      throw std::runtime_error("OSC action execution timeout");
    }
    if (active_goal_) {
      auto feedback = std::make_shared<CartesianMove::Feedback>();
      feedback->current_pose = pose_msg;
      feedback->finger_positions = {joint_positions_[6], joint_positions_[7]};
      active_goal_->publish_feedback(feedback);
    }

    if (mode_ == Mode::fingers) {
      if (!fingers_reached() && time - finger_started_at_ < finger_motion_s_) {
        if (!use_real_hardware_) {
          move_mock_fingers();
        }
        return;
      }
      // A grasped object can prevent closure. Finish the timed finger segment anyway.
      mode_ = Mode::arm;
    }
    if (arm_started_at_ == 0) {
      arm_started_at_ = time;
    }
    send_arm_torques();
    if (active_goal_ && time - arm_started_at_ >= action_duration_s_) {
      finish(true, "OSC action duration elapsed. Holding the end-effector target");
    }
  }

  void tick()
  {
    try {
      const double previous_feedback_at = last_feedback_at_;
      read_feedback();
      if (mode_ != Mode::idle && steady_seconds() - previous_feedback_at > MAX_FEEDBACK_GAP_S) {
        throw std::runtime_error("OSC feedback loop missed its deadline");
      }
      update_motion(publish_state());
    } catch (const std::exception & error) {
      if (fault_ != error.what()) {
        abort(error.what());
      }
    }
  }

  KinovaSession sdk_;
  JacoDynamics dynamics_;
  OscController osc_;
  Mode mode_ = Mode::idle;
  bool use_real_hardware_ = false, goal_reserved_ = false, has_finger_target_ = false;
  std::string fault_;
  double action_duration_s_, finger_motion_s_, watchdog_s_, max_joint_speed_, velocity_scale_;
  Vector3 tool_offset_;
  Matrix3 tool_rotation_;
  JointState joint_positions_{0, M_PI, M_PI, 0, 0, 0, 0, 0};
  JointState joint_velocities_{};
  std::array<double, 6> torque_limits_{};
  std::array<double, 2> target_fingers_{};
  double last_heartbeat_at_ = 0, last_feedback_at_ = 0, finger_started_at_ = 0, arm_started_at_ = 0;
  double deadline_ = 0;
  std::shared_ptr<GoalHandle> active_goal_;
  rclcpp_action::Server<CartesianMove>::SharedPtr action_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace jaco_vla

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<jaco_vla::CartesianDriver>();
    rclcpp::spin(node);
    node->shutdown();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("jaco_cartesian"), "%s", error.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
