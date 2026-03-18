#include <catch2/catch_test_macros.hpp>

#include "i2rt_rt/dm_frame_codec.hpp"
#include "i2rt_rt/simulated_transport.hpp"
#include "i2rt_rt/types.hpp"

using namespace i2rt_rt;

// ---------------------------------------------------------------------------
// SimulatedTransport basics
// ---------------------------------------------------------------------------

TEST_CASE("SimulatedTransport open/close lifecycle", "[transport]") {
  SimulatedTransport t;

  REQUIRE_FALSE(t.is_open());
  REQUIRE(t.open().ok());
  REQUIRE(t.is_open());
  t.close();
  REQUIRE_FALSE(t.is_open());
}

TEST_CASE("SimulatedTransport send fails when not open", "[transport]") {
  SimulatedTransport t;
  CanFrame f{.id = 1};
  auto r = t.send(f);
  REQUIRE_FALSE(r.ok());
  REQUIRE(r.error == TransportError::kNotConnected);
}

TEST_CASE("SimulatedTransport receive returns nullopt when empty", "[transport]") {
  SimulatedTransport t;
  t.open();
  REQUIRE_FALSE(t.receive(0.0).has_value());
}

TEST_CASE("SimulatedTransport responder generates feedback", "[transport]") {
  // Responder that echoes back with motor_id + 16 (p16 mode)
  auto responder = [](const CanFrame& cmd) -> std::vector<CanFrame> {
    CanFrame fb;
    fb.id = cmd.id + 16;
    // Fake feedback: error=0x1 (normal), rest zeros
    fb.data[0] = 0x10;
    fb.dlc = 8;
    return {fb};
  };

  SimulatedTransport t(responder);
  t.open();

  CanFrame cmd;
  cmd.id = 0x01;  // motor 1
  cmd.data = dm_motor_on_frame();
  cmd.dlc = 8;

  REQUIRE(t.send(cmd).ok());
  REQUIRE(t.frames_sent() == 1);

  auto fb = t.receive(0.01);
  REQUIRE(fb.has_value());
  REQUIRE(fb->id == 0x11);  // 1 + 16
  REQUIRE(((fb->data[0] & 0xF0) >> 4) == 0x1);  // normal status
}

// ---------------------------------------------------------------------------
// DM motor simulation: responder that acts like a real DM motor
// ---------------------------------------------------------------------------

TEST_CASE("SimulatedTransport with DM motor responder", "[transport]") {
  auto c = get_motor_constants(MotorType::kDM4310);

  // Simple DM responder: echoes back the commanded position/velocity/torque as feedback
  auto dm_responder = [&c](const CanFrame& cmd) -> std::vector<CanFrame> {
    // Check if this is a special command (motor on/off/etc.)
    bool is_special = true;
    for (int i = 0; i < 7; ++i) {
      if (cmd.data[i] != 0xFF) { is_special = false; break; }
    }

    CanFrame fb;
    fb.id = cmd.id + 16;
    fb.dlc = 8;

    if (is_special) {
      // Return normal status
      fb.data[0] = 0x10;  // error = 0x1 (normal)
      // Position = 0 (midpoint)
      uint32_t p_mid = float_to_uint(0.0, c.pos_min, c.pos_max, 16);
      fb.data[1] = static_cast<uint8_t>((p_mid >> 8) & 0xFF);
      fb.data[2] = static_cast<uint8_t>(p_mid & 0xFF);
      // vel = 0, torque = 0
      uint32_t v_mid = float_to_uint(0.0, c.vel_min, c.vel_max, 12);
      uint32_t t_mid = float_to_uint(0.0, c.torque_min, c.torque_max, 12);
      fb.data[3] = static_cast<uint8_t>((v_mid >> 4) & 0xFF);
      fb.data[4] = static_cast<uint8_t>(((v_mid & 0xF) << 4) | (t_mid >> 8));
      fb.data[5] = static_cast<uint8_t>(t_mid & 0xFF);
      fb.data[6] = 25;  // temp_mos
      fb.data[7] = 30;  // temp_rotor
    } else {
      // MIT command: extract position, echo it back as feedback
      uint32_t pos_u = (static_cast<uint32_t>(cmd.data[0]) << 8) | cmd.data[1];
      fb.data[0] = 0x10;  // normal
      fb.data[1] = cmd.data[0];  // echo position
      fb.data[2] = cmd.data[1];
      // Zero velocity and torque
      uint32_t v_zero = float_to_uint(0.0, c.vel_min, c.vel_max, 12);
      uint32_t t_zero = float_to_uint(0.0, c.torque_min, c.torque_max, 12);
      fb.data[3] = static_cast<uint8_t>((v_zero >> 4) & 0xFF);
      fb.data[4] = static_cast<uint8_t>(((v_zero & 0xF) << 4) | (t_zero >> 8));
      fb.data[5] = static_cast<uint8_t>(t_zero & 0xFF);
      fb.data[6] = 25;
      fb.data[7] = 30;
    }
    return {fb};
  };

  SimulatedTransport t(dm_responder);
  t.open();

  // 1) Motor ON
  CanFrame cmd_on{.id = 0x01, .data = dm_motor_on_frame(), .dlc = 8};
  REQUIRE(t.send(cmd_on).ok());
  auto fb1 = t.receive(0.01);
  REQUIRE(fb1.has_value());
  auto decoded1 = dm_feedback_decode(fb1->data, fb1->id, c);
  REQUIRE(decoded1.error == MotorErrorCode::kNormal);

  // 2) MIT command: position = 1.5 rad
  std::array<uint8_t, 8> mit_data{};
  dm_mit_encode(mit_data, 1.5, 0.0, 80.0, 2.0, 0.0, c);
  CanFrame cmd_mit{.id = 0x01, .data = mit_data, .dlc = 8};
  REQUIRE(t.send(cmd_mit).ok());

  auto fb2 = t.receive(0.01);
  REQUIRE(fb2.has_value());
  auto decoded2 = dm_feedback_decode(fb2->data, fb2->id, c);
  REQUIRE(decoded2.error == MotorErrorCode::kNormal);
  // Position should echo back ~1.5 rad (within quantization)
  REQUIRE(std::abs(decoded2.position - 1.5) < 0.001);
}
