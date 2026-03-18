#pragma once

#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "i2rt_rt/diagnostics.hpp"
#include "i2rt_rt/dm_frame_codec.hpp"
#include "i2rt_rt/model_provider.hpp"
#include "i2rt_rt/transport.hpp"
#include "i2rt_rt/triple_buffer.hpp"
#include "i2rt_rt/types.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// Motor descriptor — per-motor configuration.
// ---------------------------------------------------------------------------
struct MotorDescriptor {
  uint8_t can_id = 0;
  MotorType type = MotorType::kDM4310;
  double offset = 0.0;    // position offset (multi-turn wrap compensation)
  double direction = 1.0;  // +1 or -1 polarity
};

// ---------------------------------------------------------------------------
// Runtime configuration for init.
// ---------------------------------------------------------------------------
struct RuntimeInitConfig {
  std::vector<MotorDescriptor> motors;
  RuntimeConfig config;
  // Joint limits: [n_joints][2] — {lower, upper} in radians.
  std::vector<std::array<double, 2>> joint_limits;
};

// ---------------------------------------------------------------------------
// Runtime — owns the servo loop, transport, and model provider.
// ---------------------------------------------------------------------------
class Runtime {
 public:
  Runtime(std::unique_ptr<Transport> transport,
          std::unique_ptr<ModelProvider> model,
          RuntimeInitConfig init_config);
  ~Runtime();

  // Non-copyable, non-movable (owns a thread).
  Runtime(const Runtime&) = delete;
  Runtime& operator=(const Runtime&) = delete;

  /// Start the servo loop. Opens transport, enables motors, starts thread.
  bool start();

  /// Stop the servo loop. Disables motors, closes transport, joins thread.
  void stop();

  /// Is the servo loop running?
  bool is_running() const noexcept;

  // --- Thread-safe setters (called from Python / user thread) ---

  /// Set the desired joint command.
  void set_command(const JointCommand& cmd);

  /// Update runtime config online.
  void set_config(const RuntimeConfig& cfg);

  // --- Thread-safe getters ---

  /// Get the latest state snapshot.
  JointState get_state() const;

  /// Get diagnostics snapshot.
  DiagnosticsSnapshot get_diagnostics() const;

  /// Number of joints.
  uint32_t n_joints() const noexcept { return n_joints_; }

 private:
  void servo_loop();
  void enable_motors();
  void disable_motors();

  // Compute the full MIT command for one motor given the current mode.
  void compute_motor_command(
      uint32_t idx,
      const JointCommand& cmd,
      const JointState& state,
      double gravity_torque,
      const RuntimeConfig& cfg,
      std::array<uint8_t, 8>& out_frame) const;

  uint32_t n_joints_;
  std::vector<MotorDescriptor> motors_;
  std::vector<MotorConstants> motor_constants_;
  std::vector<std::array<double, 2>> joint_limits_;

  std::unique_ptr<Transport> transport_;
  std::unique_ptr<ModelProvider> model_;

  // Triple-buffered mailboxes.
  TripleBuffer<JointCommand> cmd_mailbox_;
  TripleBuffer<JointState> state_mailbox_;
  TripleBuffer<RuntimeConfig> config_mailbox_;

  // Diagnostics.
  Diagnostics diag_;

  // Thread-safe state for get_state() — updated by servo loop, read by any thread.
  mutable std::mutex state_mutex_;
  JointState last_published_state_;

  // Servo thread.
  std::jthread servo_thread_;
  std::atomic<bool> running_{false};

  // Absolute position tracking (per-motor, accumulates wrap-arounds).
  std::vector<double> absolute_pos_;
};

}  // namespace i2rt_rt
