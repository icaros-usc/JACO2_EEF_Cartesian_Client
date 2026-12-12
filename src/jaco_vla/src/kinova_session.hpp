#pragma once

#if __has_include(<Kinova.API.USBCommandLayerUbuntu.h>)
#include <Kinova.API.USBCommandLayerUbuntu.h>
#else
#include <Kinova.API.UsbCommandLayerUbuntu.h>
#endif
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>

namespace jaco_vla
{

inline void check_sdk_result(int code, const char * operation)
{
  if (code != NO_ERROR_KINOVA) {
    throw std::runtime_error(std::string(operation) + ": SDK error " + std::to_string(code));
  }
}

// The local driver serializes these calls and owns the only USB SDK connection.
class KinovaSession
{
public:
  KinovaSession() = default;
  KinovaSession(const KinovaSession &) = delete;
  KinovaSession & operator=(const KinovaSession &) = delete;

  void open()
  {
    const auto path = "/tmp/jaco_gen2_usb_" + std::to_string(getuid()) + ".lock";
    lock_fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (lock_fd_ < 0 || flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
      throw std::runtime_error(
        "Another native Jaco driver owns the SDK, or its lock is unavailable");
    }
    check_sdk_result(InitAPI(), "InitAPI");
    initialized_ = true;
    KinovaDevice devices[MAX_KINOVA_DEVICE]{};
    int status = 0;
    const int count = GetDevices(devices, status);
    check_sdk_result(status, "GetDevices");
    if (count != 1) {
      throw std::runtime_error(
        "Expected exactly one connected Kinova arm; found " + std::to_string(count));
    }
    if (devices[0].DeviceType != 3 && devices[0].DeviceType != 6) {
      throw std::runtime_error("Expected a non-spherical Gen2 6DOF Jaco");
    }
    check_sdk_result(SetActiveDevice(devices[0]), "SetActiveDevice");
    QuickStatus quick_status{};
    check_sdk_result(GetQuickStatus(quick_status), "GetQuickStatus");
    if (quick_status.Finger1Status != 1 || quick_status.Finger2Status != 1) {
      throw std::runtime_error(
        "Jaco fingers are not initialized (finger1=" + std::to_string(quick_status.Finger1Status) +
        ", finger2=" + std::to_string(quick_status.Finger2Status) +
        "). Use the native Kinova joystick to open and close the gripper, then restart the driver");
    }
  }

  // SDK actuator feedback uses degrees and degrees/s. Finger fields use SDK ticks.
  void read_feedback(AngularPosition & joints, AngularPosition & speed) const
  {
    check_sdk_result(GetAngularPosition(joints), "GetAngularPosition");
    check_sdk_result(GetAngularVelocity(speed), "GetAngularVelocity");
  }

  // Kinova's ROS torque subscriber uses this same SDK command, in actuator order.
  // https://github.com/Kinovarobotics/kinova-ros/blob/noetic-devel/kinova_driver/src/kinova_comm.cpp#L618
  void send_torque(const std::array<double, 6> & torque_nm)
  {
    std::array<float, COMMAND_SIZE> command{};
    for (std::size_t i = 0; i < torque_nm.size(); ++i) {
      command[i] = command_value(torque_nm[i]);
    }
    start();
    if (mode_ != Mode::torque) {
      if (mode_ == Mode::fingers) {
        check_sdk_result(EraseAllTrajectories(), "EraseAllTrajectories");
      }
      // On missed torque commands, select firmware position hold instead of zero torque.
      check_sdk_result(SetTorqueInactivityType(0), "SetTorqueInactivityType(return to position)");
      mode_ = Mode::torque;  // Cleanup must handle a mode switch that fails partway through.
      check_sdk_result(SwitchTrajectoryTorque(TORQUE), "SwitchTrajectoryTorque(TORQUE)");
    }
    // The firmware can independently leave torque mode when a protection trips.
    require_mode(TORQUE);
    check_sdk_result(SendAngularTorqueCommand(command.data()), "SendAngularTorqueCommand");
  }

  // Gen2 firmware only moves the fingers in position mode. Use the commanded
  // joint angles to hold the arm, as in Kinova's angular finger trajectory.
  // https://github.com/Kinovarobotics/kinova-ros/blob/noetic-devel/kinova_driver/src/kinova_comm.cpp#L1313
  void send_finger_position(double finger1_ticks, double finger2_ticks)
  {
    TrajectoryPoint point{};
    point.InitStruct();
    point.Position.Type = ANGULAR_POSITION;
    point.Position.HandMode = POSITION_MODE;
    point.Position.Fingers.Finger1 = command_value(finger1_ticks);
    point.Position.Fingers.Finger2 = command_value(finger2_ticks);

    start();
    if (mode_ == Mode::torque) {
      check_sdk_result(send_zero_torque(), "SendAngularTorqueCommand(zero torque)");
    }
    check_sdk_result(SwitchTrajectoryTorque(POSITION), "SwitchTrajectoryTorque(POSITION)");
    require_mode(POSITION);
    check_sdk_result(EraseAllTrajectories(), "EraseAllTrajectories");
    check_sdk_result(SetAngularControl(), "SetAngularControl");
    point.Position.Actuators = arm_hold_position();
    mode_ = Mode::fingers;
    check_sdk_result(SendBasicTrajectory(point), "SendBasicTrajectory(fingers)");
  }

  void stop()
  {
    if (!controlling_) {
      return;
    }
    // Attempt every cleanup operation even when neutralizing or switching modes fails.
    int neutral_result = NO_ERROR_KINOVA;
    if (mode_ == Mode::torque) {
      int mode = -1;
      const int result = GetTrajectoryTorqueMode(mode);
      if (result != NO_ERROR_KINOVA || mode != POSITION) {
        neutral_result = send_zero_torque();
      }
    }
    const int position_result = SwitchTrajectoryTorque(POSITION);
    int checked_mode = -1;
    const int mode_result = GetTrajectoryTorqueMode(checked_mode);
    const int clear_result = EraseAllTrajectories();
    const int stop_result = StopControlAPI();
    if (mode_result == NO_ERROR_KINOVA && checked_mode == POSITION) {
      mode_ = Mode::idle;
      controlling_ = clear_result != NO_ERROR_KINOVA || stop_result != NO_ERROR_KINOVA;
    }
    check_sdk_result(position_result, "SwitchTrajectoryTorque(POSITION)");
    check_sdk_result(mode_result, "GetTrajectoryTorqueMode");
    if (checked_mode != POSITION) {
      throw std::runtime_error("Kinova firmware did not return to position control");
    }
    check_sdk_result(clear_result, "EraseAllTrajectories");
    check_sdk_result(stop_result, "StopControlAPI");
    check_sdk_result(neutral_result, "Kinova neutral command");
  }

  ~KinovaSession()
  {
    try {
      stop();
    } catch (const std::exception & error) {
      std::fprintf(stderr, "%s\n", error.what());
    }
    if (initialized_) {
      const int result = CloseAPI();
      if (result != NO_ERROR_KINOVA) {
        std::fprintf(stderr, "CloseAPI: SDK error %d\n", result);
      }
    }
    if (lock_fd_ >= 0) {
      ::close(lock_fd_);
    }
  }

private:
  enum class Mode { idle, fingers, torque };

  void start()
  {
    if (!controlling_) {
      controlling_ = true;
      check_sdk_result(EraseAllTrajectories(), "EraseAllTrajectories");
      check_sdk_result(StartControlAPI(), "StartControlAPI");
    }
  }

  static float command_value(double value)
  {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
      throw std::runtime_error("Invalid Kinova actuator command");
    }
    return static_cast<float>(value);
  }

  static void require_mode(GENERALCONTROL_TYPE expected)
  {
    int mode = -1;
    check_sdk_result(GetTrajectoryTorqueMode(mode), "GetTrajectoryTorqueMode");
    if (mode != expected) {
      throw std::runtime_error(
        "Kinova firmware control mode is " + std::to_string(mode) + ", expected " +
        std::to_string(expected) + " (0=position, 1=torque)");
    }
  }

  static int send_zero_torque()
  {
    std::array<float, COMMAND_SIZE> zero{};
    return SendAngularTorqueCommand(zero.data());
  }

  static AngularInfo arm_hold_position()
  {
    AngularPosition hold{}, measured{};
    check_sdk_result(GetAngularCommand(hold), "GetAngularCommand");
    check_sdk_result(GetAngularPosition(measured), "GetAngularPosition");
    const auto & target = hold.Actuators;
    const auto & actual = measured.Actuators;
    const std::array<float, 6> errors{
      target.Actuator1 - actual.Actuator1, target.Actuator2 - actual.Actuator2,
      target.Actuator3 - actual.Actuator3, target.Actuator4 - actual.Actuator4,
      target.Actuator5 - actual.Actuator5, target.Actuator6 - actual.Actuator6};
    // A stale arm target must not turn a finger command into arm motion. Compare
    // the raw angles, since adding a turn can change an angular position command.
    constexpr float max_hold_error_degrees = 3;
    for (const auto error : errors) {
      if (!std::isfinite(error) || std::abs(error) > max_hold_error_degrees) {
        throw std::runtime_error(
          "Kinova commanded arm pose is too far from measured pose for finger motion");
      }
    }
    return target;
  }

  bool initialized_ = false;
  bool controlling_ = false;
  int lock_fd_ = -1;
  Mode mode_ = Mode::idle;
};

}  // namespace jaco_vla
