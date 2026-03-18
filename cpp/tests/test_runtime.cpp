#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <chrono>
#include <thread>

#include "i2rt_rt/dm_frame_codec.hpp"
#include "i2rt_rt/model_provider.hpp"
#include "i2rt_rt/runtime.hpp"
#include "i2rt_rt/simulated_transport.hpp"
#include "i2rt_rt/triple_buffer.hpp"
#include "i2rt_rt/types.hpp"

using namespace i2rt_rt;
using Catch::Matchers::WithinAbs;

// ---------------------------------------------------------------------------
// TripleBuffer tests
// ---------------------------------------------------------------------------

TEST_CASE("TripleBuffer basic write-read", "[mailbox]") {
  TripleBuffer<int> buf(0);

  auto& w = buf.write_buffer();
  w = 42;
  buf.publish();

  REQUIRE(buf.read() == 42);
}

TEST_CASE("TripleBuffer multiple writes, reader gets latest", "[mailbox]") {
  TripleBuffer<int> buf(0);

  // Write 1
  buf.write_buffer() = 10;
  buf.publish();

  // Write 2 (before read)
  buf.write_buffer() = 20;
  buf.publish();

  // Write 3
  buf.write_buffer() = 30;
  buf.publish();

  // Reader should get 30 (latest)
  REQUIRE(buf.read() == 30);
}

TEST_CASE("TripleBuffer peek returns current read buffer", "[mailbox]") {
  TripleBuffer<int> buf(99);

  // Before any read, peek returns initial value
  REQUIRE(buf.peek() == 99);

  buf.write_buffer() = 42;
  buf.publish();

  // peek still returns old value (haven't called read yet)
  REQUIRE(buf.peek() == 99);

  // Now read
  REQUIRE(buf.read() == 42);
  REQUIRE(buf.peek() == 42);
}

// ---------------------------------------------------------------------------
// Helper: create a DM motor responder for SimulatedTransport
// ---------------------------------------------------------------------------

static SimulatedTransport::Responder make_dm_responder(uint32_t n_motors) {
  // Shared state: current position per motor
  auto positions = std::make_shared<std::vector<double>>(n_motors, 0.0);

  return [n_motors, positions](const CanFrame& cmd) -> std::vector<CanFrame> {
    uint8_t motor_idx = cmd.id - 1;  // CAN IDs are 1-based
    if (motor_idx >= n_motors) return {};

    auto c = get_motor_constants(MotorType::kDM4310);
    CanFrame fb;
    fb.id = cmd.id + 16;  // p16 mode
    fb.dlc = 8;

    // Check if special command
    bool is_special = true;
    for (int i = 0; i < 7; ++i) {
      if (cmd.data[i] != 0xFF) { is_special = false; break; }
    }

    double pos = (*positions)[motor_idx];

    if (!is_special) {
      // Extract commanded position from MIT frame
      uint32_t pos_u = (static_cast<uint32_t>(cmd.data[0]) << 8) | cmd.data[1];
      double cmd_pos = uint_to_float(pos_u, c.pos_min, c.pos_max, 16);
      // Simple dynamics: move 10% toward commanded position
      pos = pos + 0.1 * (cmd_pos - pos);
      (*positions)[motor_idx] = pos;
    }

    // Encode feedback
    uint32_t p_int = float_to_uint(pos, c.pos_min, c.pos_max, 16);
    uint32_t v_int = float_to_uint(0.0, c.vel_min, c.vel_max, 12);
    uint32_t t_int = float_to_uint(0.0, c.torque_min, c.torque_max, 12);

    fb.data[0] = 0x10;  // error = normal
    fb.data[1] = static_cast<uint8_t>((p_int >> 8) & 0xFF);
    fb.data[2] = static_cast<uint8_t>(p_int & 0xFF);
    fb.data[3] = static_cast<uint8_t>((v_int >> 4) & 0xFF);
    fb.data[4] = static_cast<uint8_t>(((v_int & 0xF) << 4) | (t_int >> 8));
    fb.data[5] = static_cast<uint8_t>(t_int & 0xFF);
    fb.data[6] = 25;  // temp_mos
    fb.data[7] = 30;  // temp_rotor

    return {fb};
  };
}

// ---------------------------------------------------------------------------
// Runtime tests
// ---------------------------------------------------------------------------

TEST_CASE("Runtime starts and stops cleanly", "[runtime]") {
  auto transport = std::make_unique<SimulatedTransport>(make_dm_responder(3));
  auto model = std::make_unique<NullModelProvider>(3);

  RuntimeInitConfig cfg;
  cfg.motors = {
    {.can_id = 1, .type = MotorType::kDM4310},
    {.can_id = 2, .type = MotorType::kDM4310},
    {.can_id = 3, .type = MotorType::kDM4310},
  };
  cfg.config.servo_hz = 100.0;  // fast for testing
  cfg.config.gravity_enabled = false;
  cfg.config.stale_command_timeout_s = 10.0;  // long timeout for test

  Runtime rt(std::move(transport), std::move(model), std::move(cfg));

  REQUIRE_FALSE(rt.is_running());
  REQUIRE(rt.start());
  REQUIRE(rt.is_running());
  REQUIRE(rt.n_joints() == 3);

  // Let it run a few cycles
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  rt.stop();
  REQUIRE_FALSE(rt.is_running());

  auto diag = rt.get_diagnostics();
  REQUIRE(diag.loop_count > 0);
  REQUIRE(diag.state_count > 0);
}

TEST_CASE("Runtime state and command sequence advance", "[runtime]") {
  auto transport = std::make_unique<SimulatedTransport>(make_dm_responder(2));
  auto model = std::make_unique<NullModelProvider>(2);

  RuntimeInitConfig cfg;
  cfg.motors = {
    {.can_id = 1, .type = MotorType::kDM4310},
    {.can_id = 2, .type = MotorType::kDM4310},
  };
  cfg.config.servo_hz = 100.0;
  cfg.config.gravity_enabled = false;
  cfg.config.stale_command_timeout_s = 10.0;

  Runtime rt(std::move(transport), std::move(model), std::move(cfg));
  rt.start();

  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  auto state1 = rt.get_state();
  REQUIRE(state1.seq > 0);
  REQUIRE(state1.n_joints == 2);

  // Send a command
  JointCommand cmd{};
  cmd.mode = ControlMode::kJointImpedance;
  cmd.q_des[0] = 1.0;
  cmd.q_des[1] = -0.5;
  cmd.kp[0] = 80.0; cmd.kp[1] = 80.0;
  cmd.kd[0] = 2.0; cmd.kd[1] = 2.0;
  cmd.seq = 1;
  rt.set_command(cmd);

  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  auto state2 = rt.get_state();
  REQUIRE(state2.seq > state1.seq);

  auto diag = rt.get_diagnostics();
  REQUIRE(diag.command_count >= 1);

  rt.stop();
}

TEST_CASE("Runtime config update changes servo behavior", "[runtime]") {
  auto transport = std::make_unique<SimulatedTransport>(make_dm_responder(1));
  auto model = std::make_unique<NullModelProvider>(1);

  RuntimeInitConfig cfg;
  cfg.motors = {{.can_id = 1, .type = MotorType::kDM4310}};
  cfg.config.servo_hz = 50.0;
  cfg.config.gravity_enabled = false;
  cfg.config.stale_command_timeout_s = 10.0;

  Runtime rt(std::move(transport), std::move(model), std::move(cfg));
  rt.start();

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  auto diag1 = rt.get_diagnostics();

  // Change to faster frequency
  RuntimeConfig new_cfg = cfg.config;
  new_cfg.servo_hz = 200.0;
  rt.set_config(new_cfg);

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  auto diag2 = rt.get_diagnostics();

  // Should have more loops after speed increase
  uint64_t loops_first = diag1.loop_count;
  uint64_t loops_after = diag2.loop_count - diag1.loop_count;
  // At 50 Hz for 200ms = ~10 loops; at 200 Hz for 200ms = ~40 loops
  // After config change, the second period should have significantly more loops
  REQUIRE(loops_after > loops_first);

  rt.stop();
}
