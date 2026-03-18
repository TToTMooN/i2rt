#pragma once

#include <cstdint>

#include "i2rt_rt/types.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// DmMotorModel — simple per-motor state machine for simulation.
//
// Emulates the DM motor firmware state machine:
// - Disabled → Enabled (motor_on)
// - Enabled → Disabled (motor_off)
// - Responds to MIT commands by tracking position
// - Simple first-order dynamics (position moves toward commanded pos)
// ---------------------------------------------------------------------------
class DmMotorModel {
 public:
  explicit DmMotorModel(uint8_t can_id, MotorType type);

  /// Process a received CAN frame. Returns true if a response should be sent.
  /// If true, `response_data` is filled with the 8-byte feedback frame.
  bool process_command(const uint8_t* data, uint8_t dlc,
                       uint8_t* response_data, uint16_t& response_id);

  /// Step the motor dynamics forward by dt seconds.
  void step(double dt);

  uint8_t can_id() const noexcept { return can_id_; }
  bool is_enabled() const noexcept { return enabled_; }
  double position() const noexcept { return position_; }
  double velocity() const noexcept { return velocity_; }

 private:
  void encode_feedback(uint8_t* data) const;

  uint8_t can_id_;
  MotorType type_;
  MotorConstants constants_;
  bool enabled_ = false;

  // Motor state
  double position_ = 0.0;
  double velocity_ = 0.0;
  double torque_ = 0.0;
  double commanded_pos_ = 0.0;
  double temp_mos_ = 25.0;
  double temp_rotor_ = 30.0;

  // Simple dynamics params
  static constexpr double kPositionGain = 10.0;   // P gain for position tracking
  static constexpr double kDamping = 5.0;          // velocity damping
};

}  // namespace i2rt_rt
