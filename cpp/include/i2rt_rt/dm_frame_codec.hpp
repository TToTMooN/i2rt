#pragma once

#include <array>
#include <cstdint>

#include "i2rt_rt/types.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// DM MIT frame codec — encode/decode 8-byte CAN frames
// ---------------------------------------------------------------------------

/// Encode a MIT control command into an 8-byte CAN data payload.
/// Fields: position (16-bit), velocity (12-bit), kp (12-bit), kd (12-bit), torque (12-bit).
void dm_mit_encode(
    std::array<uint8_t, 8>& data,
    double pos, double vel, double kp, double kd, double torque,
    const MotorConstants& constants) noexcept;

/// Feedback from a single DM motor after parsing a response frame.
struct DmFeedback {
  uint8_t motor_id = 0;
  MotorErrorCode error = MotorErrorCode::kDisabled;
  double position = 0.0;
  double velocity = 0.0;
  double torque = 0.0;
  double temp_mos = 0.0;
  double temp_rotor = 0.0;
};

/// Decode an 8-byte DM feedback frame.
/// `arbitration_id` is the CAN arbitration ID from the received message.
DmFeedback dm_feedback_decode(
    const std::array<uint8_t, 8>& data,
    uint16_t arbitration_id,
    const MotorConstants& constants) noexcept;

// ---------------------------------------------------------------------------
// Special command frames
// ---------------------------------------------------------------------------

/// Motor ON command: 0xFF*7 + 0xFC
constexpr std::array<uint8_t, 8> dm_motor_on_frame() noexcept {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
}

/// Motor OFF command: 0xFF*7 + 0xFD
constexpr std::array<uint8_t, 8> dm_motor_off_frame() noexcept {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
}

/// Save zero position command: 0xFF*7 + 0xFE
constexpr std::array<uint8_t, 8> dm_save_zero_frame() noexcept {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
}

/// Clear error command: 0xFF*7 + 0xFB
constexpr std::array<uint8_t, 8> dm_clear_error_frame() noexcept {
  return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
}

// ---------------------------------------------------------------------------
// Utility: float <-> uint quantization (matching Python float_to_uint / uint_to_float)
// ---------------------------------------------------------------------------

/// Quantize a float into an unsigned integer with given range and bit width.
constexpr uint32_t float_to_uint(double x, double x_min, double x_max, int bits) noexcept {
  if (x > x_max) x = x_max;
  if (x < x_min) x = x_min;
  double span = x_max - x_min;
  uint32_t max_val = (1u << bits) - 1;
  return static_cast<uint32_t>((x - x_min) * max_val / span);
}

/// Dequantize an unsigned integer back to a float.
constexpr double uint_to_float(uint32_t x_int, double x_min, double x_max, int bits) noexcept {
  double span = x_max - x_min;
  uint32_t max_val = (1u << bits) - 1;
  return (static_cast<double>(x_int) * span / max_val) + x_min;
}

}  // namespace i2rt_rt
