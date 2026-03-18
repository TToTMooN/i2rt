#include "i2rt_rt/runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "i2rt_rt/socketcan_transport.hpp"

namespace i2rt_rt {

using Clock = std::chrono::steady_clock;

Runtime::Runtime(std::unique_ptr<Transport> transport,
                 std::unique_ptr<ModelProvider> model,
                 RuntimeInitConfig init_config)
    : n_joints_(static_cast<uint32_t>(init_config.motors.size())),
      motors_(std::move(init_config.motors)),
      joint_limits_(std::move(init_config.joint_limits)),
      transport_(std::move(transport)),
      model_(std::move(model)) {

  // Precompute motor constants.
  motor_constants_.reserve(n_joints_);
  for (auto& m : motors_) {
    motor_constants_.push_back(get_motor_constants(m.type));
  }

  // Initialize mailboxes.
  JointCommand cmd_init{};
  cmd_init.n_joints = n_joints_;
  cmd_mailbox_.reset(cmd_init);

  JointState state_init{};
  state_init.n_joints = n_joints_;
  state_mailbox_.reset(state_init);

  config_mailbox_.reset(init_config.config);

  // Absolute position tracking.
  absolute_pos_.resize(n_joints_, 0.0);
}

Runtime::~Runtime() { stop(); }

bool Runtime::start() {
  if (running_.load(std::memory_order_acquire)) return false;

  auto result = transport_->open();
  if (!result.ok()) return false;

  // Set CAN receive filters to only accept response IDs (motor_id + 16 in p16 mode).
  // This prevents the runtime from seeing its own echoed command frames on vcan.
  auto* socketcan = dynamic_cast<SocketCanTransport*>(transport_.get());
  if (socketcan) {
    std::vector<uint32_t> response_ids;
    for (auto& m : motors_) {
      response_ids.push_back(m.can_id + 16);
    }
    socketcan->set_receive_filters(response_ids);
  }

  enable_motors();

  // Drain any stale/echoed frames from the socket before starting the servo loop.
  // On vcan, enable_motors leaves echoed frames in the buffer that would confuse
  // the first servo loop iteration.
  for (int i = 0; i < 50; ++i) {
    auto stale = transport_->receive(0.001);
    if (!stale.has_value()) break;
  }

  diag_.reset();
  running_.store(true, std::memory_order_release);
  servo_thread_ = std::jthread([this](std::stop_token) { servo_loop(); });

  return true;
}

void Runtime::stop() {
  if (!running_.load(std::memory_order_acquire)) return;

  running_.store(false, std::memory_order_release);
  if (servo_thread_.joinable()) {
    servo_thread_.join();
  }

  disable_motors();
  transport_->close();
}

bool Runtime::is_running() const noexcept {
  return running_.load(std::memory_order_acquire);
}

void Runtime::set_command(const JointCommand& cmd) {
  auto& buf = cmd_mailbox_.write_buffer();
  buf = cmd;
  buf.n_joints = n_joints_;
  cmd_mailbox_.publish();
  diag_.command_count.fetch_add(1, std::memory_order_relaxed);
}

void Runtime::set_config(const RuntimeConfig& cfg) {
  auto& buf = config_mailbox_.write_buffer();
  buf = cfg;
  config_mailbox_.publish();
}

JointState Runtime::get_state() const {
  // Return the last published state. This is updated by the servo thread
  // after each cycle. Thread-safe: last_published_state_ is written under
  // the servo loop (single writer) and read here (any reader thread).
  // The std::atomic would be ideal but JointState is too large for atomic.
  // Instead we use a mutex.
  std::lock_guard lock(state_mutex_);
  return last_published_state_;
}

DiagnosticsSnapshot Runtime::get_diagnostics() const {
  return snapshot(diag_);
}

void Runtime::enable_motors() {
  for (auto& m : motors_) {
    CanFrame frame;
    frame.id = m.can_id;
    frame.data = dm_motor_on_frame();
    frame.dlc = 8;

    transport_->send(frame);
    // Read response — filter by expected ID to skip echoed command frames.
    uint32_t expected_id = m.can_id + 16;
    for (int attempt = 0; attempt < 3; ++attempt) {
      auto resp = transport_->receive(0.1);
      if (!resp.has_value()) break;
      if (resp->id == expected_id) {
        auto fb = dm_feedback_decode(resp->data, resp->id, get_motor_constants(m.type));
        if (fb.error != MotorErrorCode::kNormal && fb.error != MotorErrorCode::kDisabled) {
          CanFrame clear_frame;
          clear_frame.id = m.can_id;
          clear_frame.data = dm_clear_error_frame();
          clear_frame.dlc = 8;
          transport_->send(clear_frame);
          // Drain responses.
          for (int j = 0; j < 3; ++j) {
            auto r = transport_->receive(0.05);
            if (!r.has_value()) break;
          }
          transport_->send(frame);
          for (int j = 0; j < 3; ++j) {
            auto r = transport_->receive(0.1);
            if (!r.has_value() || r->id == expected_id) break;
          }
        }
        break;
      }
    }
  }

  // Read initial positions — filter by expected response ID to skip echoed frames.
  for (uint32_t i = 0; i < n_joints_; ++i) {
    std::array<uint8_t, 8> data{};
    dm_mit_encode(data, 0.0, 0.0, 0.0, 0.0, 0.0, motor_constants_[i]);
    CanFrame frame{.id = motors_[i].can_id, .data = data, .dlc = 8};
    transport_->send(frame);

    uint32_t expected_id = motors_[i].can_id + 16;
    for (int attempt = 0; attempt < 3; ++attempt) {
      auto resp = transport_->receive(0.05);
      if (!resp.has_value()) break;
      if (resp->id == expected_id) {
        auto fb = dm_feedback_decode(resp->data, resp->id, motor_constants_[i]);
        absolute_pos_[i] = fb.position;
        break;
      }
    }
  }
}

void Runtime::disable_motors() {
  for (auto& m : motors_) {
    CanFrame frame;
    frame.id = m.can_id;
    frame.data = dm_motor_off_frame();
    frame.dlc = 8;
    transport_->send(frame);
    transport_->receive(0.05);
  }
}

void Runtime::compute_motor_command(
    uint32_t idx,
    const JointCommand& cmd,
    const JointState& state,
    double gravity_torque,
    const RuntimeConfig& cfg,
    std::array<uint8_t, 8>& out_frame) const {

  const auto& c = motor_constants_[idx];
  const auto& m = motors_[idx];

  double q_des = 0.0, dq_des = 0.0, kp = 0.0, kd = 0.0, tau = 0.0;

  switch (cmd.mode) {
    case ControlMode::kZeroTorque:
      // All zeros — motor will be compliant.
      break;

    case ControlMode::kGravityComp:
      // Only gravity torque, no position/velocity tracking.
      tau = cfg.gravity_enabled ? cfg.gravity_scale * gravity_torque : 0.0;
      break;

    case ControlMode::kJointHold:
      // Hold at desired position with gains + gravity.
      q_des = cmd.q_des[idx];
      kp = cmd.kp[idx];
      kd = cmd.kd[idx];
      tau = cfg.gravity_enabled ? cfg.gravity_scale * gravity_torque : 0.0;
      break;

    case ControlMode::kJointImpedance:
      // Full impedance: position, velocity, gains, feedforward + gravity.
      q_des = cmd.q_des[idx];
      dq_des = cmd.dq_des[idx];
      kp = cmd.kp[idx];
      kd = cmd.kd[idx];
      tau = cmd.tau_ff[idx] + (cfg.gravity_enabled ? cfg.gravity_scale * gravity_torque : 0.0);
      break;

    case ControlMode::kMitPassthrough:
      // User provides raw MIT fields after safety clipping.
      q_des = cmd.q_des[idx];
      dq_des = cmd.dq_des[idx];
      kp = cmd.kp[idx];
      kd = cmd.kd[idx];
      tau = cmd.tau_ff[idx];
      break;
  }

  // Torque clip.
  tau = std::clamp(tau, -cfg.torque_clip, cfg.torque_clip);

  // Joint limit clip on position.
  if (cfg.enforce_joint_limits && idx < joint_limits_.size()) {
    q_des = std::clamp(q_des, joint_limits_[idx][0], joint_limits_[idx][1]);
  }

  // Transform from sim space to motor space.
  double motor_pos = q_des * m.direction + m.offset;
  double motor_vel = dq_des * m.direction;
  double motor_tau = tau * m.direction;

  dm_mit_encode(out_frame, motor_pos, motor_vel, kp, kd, motor_tau, c);
}

void Runtime::servo_loop() {
  int64_t loop_sum_ns = 0;
  auto last_time = Clock::now();

  // Read initial config.
  auto cfg = config_mailbox_.read();
  auto period = std::chrono::duration<double>(1.0 / cfg.servo_hz);

  // Gravity buffer (preallocated, no allocs in loop).
  std::vector<double> gravity_buf(n_joints_, 0.0);

  // Stale command tracking.
  auto last_cmd_time = Clock::now();
  uint64_t last_cmd_seq = 0;

  // Local copy of last known good state — used to carry forward values
  // for motors whose responses are missed in a given cycle.
  JointState last_good_state{};
  last_good_state.n_joints = n_joints_;

  while (running_.load(std::memory_order_acquire)) {
    auto loop_start = Clock::now();

    // Read latest config.
    cfg = config_mailbox_.read();
    period = std::chrono::duration<double>(1.0 / cfg.servo_hz);

    // Read latest command.
    const auto& cmd = cmd_mailbox_.read();

    // Use our local last-good state for gravity computation and carry-forward.

    // Compute gravity compensation.
    if (cfg.gravity_enabled && model_) {
      std::span<const double> q_span(last_good_state.q.data(), n_joints_);
      std::span<double> g_span(gravity_buf.data(), n_joints_);
      model_->gravity(q_span, g_span);
    } else {
      std::fill(gravity_buf.begin(), gravity_buf.end(), 0.0);
    }

    // Stale command watchdog.
    if (cmd.seq != last_cmd_seq) {
      last_cmd_seq = cmd.seq;
      last_cmd_time = loop_start;
    }
    bool stale = std::chrono::duration<double>(loop_start - last_cmd_time).count() > cfg.stale_command_timeout_s;
    if (stale) {
      diag_.stale_cmd_count.fetch_add(1, std::memory_order_relaxed);
    }

    // --- Phase 0: Drain stale responses from previous cycle ---
    // If the previous cycle timed out on some motors, their responses may
    // still be in the socket buffer. Reading them now prevents them from
    // contaminating this cycle's response matching.
    for (int drain = 0; drain < 20; ++drain) {
      if (!transport_->receive(0.0001).has_value()) break;  // 0.1ms per drain read
    }

    // --- Phase 1: Send ALL commands ---
    // Copy the previous state into the write buffer so that joints whose
    // responses are missed this cycle retain their last known values
    // (instead of stale zeros from the recycled triple-buffer slot).
    auto& state_buf = state_mailbox_.write_buffer();
    state_buf = last_good_state;
    state_buf.n_joints = n_joints_;

    for (uint32_t i = 0; i < n_joints_; ++i) {
      std::array<uint8_t, 8> frame_data{};

      if (stale && cmd.mode != ControlMode::kZeroTorque) {
        JointCommand safe_cmd{};
        safe_cmd.mode = ControlMode::kGravityComp;
        safe_cmd.n_joints = n_joints_;
        compute_motor_command(i, safe_cmd, last_good_state, gravity_buf[i], cfg, frame_data);
      } else {
        compute_motor_command(i, cmd, last_good_state, gravity_buf[i], cfg, frame_data);
      }

      CanFrame can_frame{.id = motors_[i].can_id, .data = frame_data, .dlc = 8};
      transport_->send(can_frame);
    }

    // --- Phase 2: Collect ALL responses, match by CAN ID ---
    // On vcan, the sim server may batch-process commands and respond out of
    // order. We collect all responses and sort them by motor ID.
    std::array<bool, kMaxJoints> got_response{};
    uint32_t responses_needed = n_joints_;
    uint32_t responses_got = 0;

    // Build a lookup: response CAN ID → motor index.
    // response_id = motor_can_id + 16 (p16 mode).
    auto id_to_idx = [this](uint32_t can_id) -> int {
      for (uint32_t j = 0; j < n_joints_; ++j) {
        if (motors_[j].can_id + 16 == can_id) return static_cast<int>(j);
      }
      return -1;
    };

    // Read responses with a total timeout budget.
    double total_timeout = 0.005 * n_joints_;  // 5ms per motor
    auto deadline = Clock::now() + std::chrono::duration<double>(total_timeout);

    while (responses_got < responses_needed && Clock::now() < deadline) {
      double remaining = std::chrono::duration<double>(deadline - Clock::now()).count();
      if (remaining <= 0) break;
      auto resp = transport_->receive(std::min(remaining, 0.005));
      if (!resp.has_value()) continue;

      int idx = id_to_idx(resp->id);
      if (idx < 0 || got_response[idx]) continue;  // unknown or duplicate

      got_response[idx] = true;
      ++responses_got;

      auto fb = dm_feedback_decode(resp->data, resp->id, motor_constants_[idx]);

      // Update absolute position.
      // If within the motor's reportable range, use raw feedback directly.
      // Only do wrap-around tracking for multi-turn joints (e.g. grippers
      // that rotate beyond the motor's position range).
      double pos_min = motor_constants_[idx].pos_min;
      double pos_max = motor_constants_[idx].pos_max;
      double pos_range = pos_max - pos_min;
      if (absolute_pos_[idx] >= pos_min && absolute_pos_[idx] <= pos_max) {
        absolute_pos_[idx] = fb.position;
      } else {
        double prev_wrapped = std::fmod(absolute_pos_[idx], pos_range);
        if (prev_wrapped > pos_max) prev_wrapped -= pos_range;
        if (prev_wrapped < pos_min) prev_wrapped += pos_range;
        double delta = fb.position - prev_wrapped;
        if (delta > pos_range / 2.0) delta -= pos_range;
        if (delta < -pos_range / 2.0) delta += pos_range;
        absolute_pos_[idx] += delta;
      }

      // Convert to sim space.
      state_buf.q[idx] = (absolute_pos_[idx] - motors_[idx].offset) * motors_[idx].direction;
      state_buf.dq[idx] = fb.velocity * motors_[idx].direction;
      state_buf.tau_meas[idx] = fb.torque * motors_[idx].direction;
      state_buf.temp_mos[idx] = fb.temp_mos;
      state_buf.temp_rotor[idx] = fb.temp_rotor;
    }

    diag_.timeout_count.fetch_add(responses_needed - responses_got, std::memory_order_relaxed);

    // Timestamp and publish state.
    auto now = Clock::now();
    state_buf.monotonic_time_sec = std::chrono::duration<double>(now.time_since_epoch()).count();
    state_buf.seq = diag_.loop_count.load(std::memory_order_relaxed) + 1;
    // Update last_good_state only for joints that got a fresh response.
    // Joints that timed out retain their previous good values.
    for (uint32_t j = 0; j < n_joints_; ++j) {
      if (got_response[j]) {
        last_good_state.q[j] = state_buf.q[j];
        last_good_state.dq[j] = state_buf.dq[j];
        last_good_state.tau_meas[j] = state_buf.tau_meas[j];
        last_good_state.temp_mos[j] = state_buf.temp_mos[j];
        last_good_state.temp_rotor[j] = state_buf.temp_rotor[j];
      }
    }
    last_good_state.seq = state_buf.seq;
    last_good_state.monotonic_time_sec = state_buf.monotonic_time_sec;
    last_good_state.n_joints = n_joints_;

    state_mailbox_.publish();
    {
      std::lock_guard lock(state_mutex_);
      last_published_state_ = last_good_state;
    }
    diag_.state_count.fetch_add(1, std::memory_order_relaxed);

    // Loop timing diagnostics.
    auto loop_end = Clock::now();
    int64_t loop_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(loop_end - loop_start).count();
    diag_.last_loop_ns.store(loop_ns, std::memory_order_relaxed);

    int64_t prev_max = diag_.max_loop_ns.load(std::memory_order_relaxed);
    if (loop_ns > prev_max) {
      diag_.max_loop_ns.store(loop_ns, std::memory_order_relaxed);
    }

    uint64_t count = diag_.loop_count.fetch_add(1, std::memory_order_relaxed) + 1;
    loop_sum_ns += loop_ns;
    diag_.mean_loop_ns.store(loop_sum_ns / static_cast<int64_t>(count), std::memory_order_relaxed);

    // Overrun detection.
    auto expected_ns = static_cast<int64_t>(1e9 / cfg.servo_hz);
    if (loop_ns > 2 * expected_ns) {
      diag_.overrun_count.fetch_add(1, std::memory_order_relaxed);
    }

    // Sleep until next period.
    auto target = loop_start + std::chrono::duration_cast<Clock::duration>(period);
    auto remaining = target - Clock::now();
    if (remaining.count() > 0) {
      // Busy-wait for the last 1ms for precision, sleep the rest.
      auto sleep_target = target - std::chrono::microseconds(1000);
      if (Clock::now() < sleep_target) {
        std::this_thread::sleep_until(sleep_target);
      }
      // Busy wait for remaining time.
      while (Clock::now() < target) {
        // spin
      }
    }
  }
}

}  // namespace i2rt_rt
