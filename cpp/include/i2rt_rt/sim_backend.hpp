#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "i2rt_rt/dm_frame_codec.hpp"
#include "i2rt_rt/dm_motor_model.hpp"
#include "i2rt_rt/types.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// SimMotorBackend — abstract interface for dm_sim_server motor simulation.
// ---------------------------------------------------------------------------
class SimMotorBackend {
 public:
  virtual ~SimMotorBackend() = default;

  /// Process a received CAN command for motor `idx`.
  /// Decodes the MIT command and applies it to the simulated motor.
  /// Returns true if a response should be sent.
  virtual bool process_command(uint32_t idx, const uint8_t* data, uint8_t dlc,
                               uint8_t* response_data, uint16_t& response_id) = 0;

  /// Step all motors forward by dt seconds.
  virtual void step(double dt) = 0;

  /// Number of motors.
  virtual uint32_t n_motors() const noexcept = 0;

  /// CAN ID for motor at index.
  virtual uint8_t can_id(uint32_t idx) const noexcept = 0;
};

// ---------------------------------------------------------------------------
// SimpleSimBackend — uses independent DmMotorModel per motor (Phase 1).
// No coupling between joints, no MuJoCo.
// ---------------------------------------------------------------------------
class SimpleSimBackend final : public SimMotorBackend {
 public:
  SimpleSimBackend(const std::vector<uint8_t>& can_ids,
                   const std::vector<MotorType>& types);

  bool process_command(uint32_t idx, const uint8_t* data, uint8_t dlc,
                       uint8_t* response_data, uint16_t& response_id) override;
  void step(double dt) override;
  uint32_t n_motors() const noexcept override;
  uint8_t can_id(uint32_t idx) const noexcept override;

 private:
  std::vector<DmMotorModel> motors_;
};

// ---------------------------------------------------------------------------
// Transmission parameters for one motor (motor ↔ joint space mapping).
//
// Joint → Motor:  motor_pos = joint_pos * direction + offset
//                 motor_vel = joint_vel * direction
//                 motor_tau = joint_tau * direction
//
// Motor → Joint:  joint_pos = (motor_pos - offset) * direction
//                 (since direction is ±1, multiplying is the same as dividing)
// ---------------------------------------------------------------------------
struct TransmissionParams {
  double direction = 1.0;  // +1 or -1
  double offset = 0.0;     // position offset in motor space
};

// ---------------------------------------------------------------------------
// MujocoSimBackend — MuJoCo-backed simulation (Phase 2).
//
// Each motor's MIT PD is computed in motor space, then the resulting torque
// is transformed to joint space and applied to MuJoCo. After stepping,
// joint state is transformed back to motor space for the feedback frame.
// ---------------------------------------------------------------------------
class MujocoSimBackend final : public SimMotorBackend {
 public:
  MujocoSimBackend(const std::string& mjcf_path,
                   const std::vector<uint8_t>& can_ids,
                   const std::vector<MotorType>& types,
                   const std::vector<TransmissionParams>& transmission,
                   int substeps = 4);
  ~MujocoSimBackend() override;

  bool process_command(uint32_t idx, const uint8_t* data, uint8_t dlc,
                       uint8_t* response_data, uint16_t& response_id) override;
  void step(double dt) override;
  uint32_t n_motors() const noexcept override;
  uint8_t can_id(uint32_t idx) const noexcept override;

 private:
  struct PerMotorState {
    uint8_t can_id = 0;
    MotorType type = MotorType::kDM4310;
    MotorConstants constants;
    TransmissionParams transmission;
    bool enabled = false;

    // Has this motor received at least one real MIT command?
    // Until then, hold position at initial pose (don't let gravity pull).
    bool has_received_mit = false;

    // Latest MIT command (motor space)
    double cmd_pos = 0.0;
    double cmd_vel = 0.0;
    double cmd_kp = 0.0;
    double cmd_kd = 0.0;
    double cmd_tau_ff = 0.0;

    // Current motor-space state (derived from MuJoCo joint state)
    double pos = 0.0;
    double vel = 0.0;
    double torque = 0.0;
  };

  void encode_feedback(const PerMotorState& m, uint8_t* data) const;
  void sync_state_from_mujoco();

  std::vector<PerMotorState> motors_;
  int substeps_;

  struct PlantImpl;
  std::unique_ptr<PlantImpl> plant_;
};

}  // namespace i2rt_rt
