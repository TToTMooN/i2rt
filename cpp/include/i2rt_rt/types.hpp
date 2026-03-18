#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace i2rt_rt {

// Maximum joints we support in a single chain.
inline constexpr std::size_t kMaxJoints = 12;

// ---------------------------------------------------------------------------
// Control modes
// ---------------------------------------------------------------------------
enum class ControlMode : uint8_t {
  kZeroTorque = 0,
  kGravityComp,
  kJointHold,
  kJointImpedance,
  kMitPassthrough,
};

// ---------------------------------------------------------------------------
// Motor constants (matches Python MotorType / MotorConstants)
// ---------------------------------------------------------------------------
struct MotorConstants {
  double pos_min;
  double pos_max;
  double vel_min;
  double vel_max;
  double torque_min;
  double torque_max;
  double kp_min = 0.0;
  double kp_max = 500.0;
  double kd_min = 0.0;
  double kd_max = 5.0;
};

enum class MotorType : uint8_t {
  kDM4310 = 0,
  kDM4310V,
  kDM4340,
  kDM6248,
  kDM3507,
  kDM8009,
  kDMH6215,
  kDMH6215MIT,
  kDMFlowWheel,
};

/// Get compile-time motor constants for a given motor type.
constexpr MotorConstants get_motor_constants(MotorType type) noexcept {
  switch (type) {
    case MotorType::kDM4310:
      return {-12.5, 12.5, -30.0, 30.0, -10.0, 10.0};
    case MotorType::kDM4310V:
    case MotorType::kDMFlowWheel:
    case MotorType::kDMH6215:
      return {-3.1415926, 3.1415926, -30.0, 30.0, -10.0, 10.0};
    case MotorType::kDM4340:
      return {-12.5, 12.5, -10.0, 10.0, -28.0, 28.0};
    case MotorType::kDM6248:
      return {-12.5, 12.5, -20.0, 20.0, -120.0, 120.0};
    case MotorType::kDM3507:
      return {-12.5, 12.5, -50.0, 50.0, -5.0, 5.0};
    case MotorType::kDM8009:
      return {-12.5, 12.5, -45.0, 45.0, -54.0, 54.0};
    case MotorType::kDMH6215MIT:
      return {-12.5, 12.5, -45.0, 45.0, -10.0, 10.0};
  }
  // Unreachable, but satisfy compilers.
  return {-12.5, 12.5, -30.0, 30.0, -10.0, 10.0};
}

// ---------------------------------------------------------------------------
// Joint state / command (fixed-size for RT safety)
// ---------------------------------------------------------------------------
struct JointState {
  std::array<double, kMaxJoints> q{};
  std::array<double, kMaxJoints> dq{};
  std::array<double, kMaxJoints> tau_meas{};
  std::array<double, kMaxJoints> temp_mos{};
  std::array<double, kMaxJoints> temp_rotor{};
  uint64_t seq = 0;
  double monotonic_time_sec = 0.0;
  uint32_t n_joints = 0;
};

struct JointCommand {
  ControlMode mode = ControlMode::kZeroTorque;
  std::array<double, kMaxJoints> q_des{};
  std::array<double, kMaxJoints> dq_des{};
  std::array<double, kMaxJoints> tau_ff{};
  std::array<double, kMaxJoints> kp{};
  std::array<double, kMaxJoints> kd{};
  uint64_t seq = 0;
  uint32_t n_joints = 0;
};

struct RuntimeConfig {
  double servo_hz = 250.0;
  bool gravity_enabled = true;
  double gravity_scale = 1.0;
  double torque_clip = 10.0;
  bool enforce_joint_limits = true;
  bool enable_thermal_checks = true;
  double stale_command_timeout_s = 0.1;  // watchdog
};

// ---------------------------------------------------------------------------
// Motor error codes (matches Python MotorErrorCode)
// ---------------------------------------------------------------------------
enum class MotorErrorCode : uint8_t {
  kDisabled = 0x0,
  kNormal = 0x1,
  kOverVoltage = 0x8,
  kUnderVoltage = 0x9,
  kOverCurrent = 0xA,
  kMosfetOverTemp = 0xB,
  kMotorOverTemp = 0xC,
  kLostCommunication = 0xD,
  kOverload = 0xE,
};

}  // namespace i2rt_rt
