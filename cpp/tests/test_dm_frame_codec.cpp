#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "i2rt_rt/dm_frame_codec.hpp"
#include "i2rt_rt/types.hpp"

using namespace i2rt_rt;
using Catch::Matchers::WithinAbs;

// ---------------------------------------------------------------------------
// float_to_uint / uint_to_float round-trip
// ---------------------------------------------------------------------------

TEST_CASE("float_to_uint round-trip at midpoint", "[codec]") {
  // midpoint of [-12.5, 12.5] with 16 bits should be ~32767 or 32768
  uint32_t mid = float_to_uint(0.0, -12.5, 12.5, 16);
  double back = uint_to_float(mid, -12.5, 12.5, 16);
  REQUIRE_THAT(back, WithinAbs(0.0, 0.001));
}

TEST_CASE("float_to_uint clamps out-of-range", "[codec]") {
  uint32_t val = float_to_uint(100.0, -12.5, 12.5, 16);
  REQUIRE(val == 65535);  // clamped to max

  val = float_to_uint(-100.0, -12.5, 12.5, 16);
  REQUIRE(val == 0);  // clamped to min
}

TEST_CASE("float_to_uint boundary values", "[codec]") {
  REQUIRE(float_to_uint(-12.5, -12.5, 12.5, 16) == 0);
  REQUIRE(float_to_uint(12.5, -12.5, 12.5, 16) == 65535);
}

// ---------------------------------------------------------------------------
// MIT encode/decode round-trip
// ---------------------------------------------------------------------------

TEST_CASE("MIT encode-decode round-trip for DM4310", "[codec]") {
  auto c = get_motor_constants(MotorType::kDM4310);

  double pos = 1.5, vel = 5.0, kp = 80.0, kd = 2.0, torque = 3.0;

  std::array<uint8_t, 8> frame{};
  dm_mit_encode(frame, pos, vel, kp, kd, torque, c);

  // Decode as if we received it back (bytes 1-7 match, byte 0 has error nibble)
  // Simulate a feedback frame: error=0x1 (normal) in upper nibble of data[0]
  // But note: in the DM protocol, the command frame and feedback frame have
  // DIFFERENT layouts. The encode is for commands, decode is for feedback.
  // For a pure round-trip test of quantization, we test encode -> extract -> decode.

  // Extract the quantized integers from the encoded frame
  uint32_t pos_u = (static_cast<uint32_t>(frame[0]) << 8) | frame[1];
  uint32_t vel_u = (static_cast<uint32_t>(frame[2]) << 4) | (frame[3] >> 4);
  uint32_t kp_u  = (static_cast<uint32_t>(frame[3] & 0xF) << 8) | frame[4];
  uint32_t kd_u  = (static_cast<uint32_t>(frame[5]) << 4) | (frame[6] >> 4);
  uint32_t tor_u = (static_cast<uint32_t>(frame[6] & 0xF) << 8) | frame[7];

  double pos_back = uint_to_float(pos_u, c.pos_min, c.pos_max, 16);
  double vel_back = uint_to_float(vel_u, c.vel_min, c.vel_max, 12);
  double kp_back  = uint_to_float(kp_u,  c.kp_min,  c.kp_max,  12);
  double kd_back  = uint_to_float(kd_u,  c.kd_min,  c.kd_max,  12);
  double tor_back = uint_to_float(tor_u, c.torque_min, c.torque_max, 12);

  // 16-bit position: tolerance = 25.0/65535 ≈ 0.0004
  REQUIRE_THAT(pos_back, WithinAbs(pos, 0.001));
  // 12-bit fields: tolerance = range/4095
  REQUIRE_THAT(vel_back, WithinAbs(vel, 0.02));
  REQUIRE_THAT(kp_back, WithinAbs(kp, 0.15));
  REQUIRE_THAT(kd_back, WithinAbs(kd, 0.002));
  REQUIRE_THAT(tor_back, WithinAbs(torque, 0.01));
}

TEST_CASE("MIT encode-decode round-trip for DM4340", "[codec]") {
  auto c = get_motor_constants(MotorType::kDM4340);

  double pos = -3.0, vel = -2.5, kp = 200.0, kd = 4.0, torque = -15.0;

  std::array<uint8_t, 8> frame{};
  dm_mit_encode(frame, pos, vel, kp, kd, torque, c);

  uint32_t pos_u = (static_cast<uint32_t>(frame[0]) << 8) | frame[1];
  uint32_t vel_u = (static_cast<uint32_t>(frame[2]) << 4) | (frame[3] >> 4);
  uint32_t tor_u = (static_cast<uint32_t>(frame[6] & 0xF) << 8) | frame[7];

  double pos_back = uint_to_float(pos_u, c.pos_min, c.pos_max, 16);
  double vel_back = uint_to_float(vel_u, c.vel_min, c.vel_max, 12);
  double tor_back = uint_to_float(tor_u, c.torque_min, c.torque_max, 12);

  REQUIRE_THAT(pos_back, WithinAbs(pos, 0.001));
  REQUIRE_THAT(vel_back, WithinAbs(vel, 0.01));
  REQUIRE_THAT(tor_back, WithinAbs(torque, 0.02));
}

// ---------------------------------------------------------------------------
// Feedback decode
// ---------------------------------------------------------------------------

TEST_CASE("Feedback decode parses error code and fields", "[codec]") {
  auto c = get_motor_constants(MotorType::kDM4310);

  // Construct a synthetic feedback frame:
  // Byte 0: error nibble (0x1 = normal) in upper 4 bits, lower 4 are part of motor id reporting
  // Bytes 1-2: position (16-bit)
  // Bytes 3-4: velocity (12-bit) | torque high nibble
  // Byte 5: torque low byte
  // Byte 6: temp_mos
  // Byte 7: temp_rotor

  // Encode known position=0.0 -> midpoint uint = 32767
  uint32_t p_int = float_to_uint(0.0, c.pos_min, c.pos_max, 16);
  uint32_t v_int = float_to_uint(0.0, c.vel_min, c.vel_max, 12);
  uint32_t t_int = float_to_uint(0.0, c.torque_min, c.torque_max, 12);

  std::array<uint8_t, 8> data{};
  data[0] = 0x10;  // error = 0x1 (normal)
  data[1] = static_cast<uint8_t>((p_int >> 8) & 0xFF);
  data[2] = static_cast<uint8_t>(p_int & 0xFF);
  data[3] = static_cast<uint8_t>((v_int >> 4) & 0xFF);
  data[4] = static_cast<uint8_t>(((v_int & 0xF) << 4) | (t_int >> 8));
  data[5] = static_cast<uint8_t>(t_int & 0xFF);
  data[6] = 35;  // temp_mos = 35°C
  data[7] = 42;  // temp_rotor = 42°C

  auto fb = dm_feedback_decode(data, 0x11, c);  // arb_id 0x11 -> motor_id = 1 (p16 mode)

  REQUIRE(fb.motor_id == 1);
  REQUIRE(fb.error == MotorErrorCode::kNormal);
  REQUIRE_THAT(fb.position, WithinAbs(0.0, 0.001));
  REQUIRE_THAT(fb.velocity, WithinAbs(0.0, 0.02));
  REQUIRE_THAT(fb.torque, WithinAbs(0.0, 0.01));
  REQUIRE(fb.temp_mos == 35.0);
  REQUIRE(fb.temp_rotor == 42.0);
}

// ---------------------------------------------------------------------------
// Special frames
// ---------------------------------------------------------------------------

TEST_CASE("Special command frames have correct byte patterns", "[codec]") {
  auto on = dm_motor_on_frame();
  REQUIRE(on[7] == 0xFC);
  for (int i = 0; i < 7; ++i) REQUIRE(on[i] == 0xFF);

  auto off = dm_motor_off_frame();
  REQUIRE(off[7] == 0xFD);

  auto zero = dm_save_zero_frame();
  REQUIRE(zero[7] == 0xFE);

  auto clear = dm_clear_error_frame();
  REQUIRE(clear[7] == 0xFB);
}

// ---------------------------------------------------------------------------
// Motor constants
// ---------------------------------------------------------------------------

TEST_CASE("Motor constants match Python values", "[types]") {
  auto c4310 = get_motor_constants(MotorType::kDM4310);
  REQUIRE(c4310.pos_min == -12.5);
  REQUIRE(c4310.pos_max == 12.5);
  REQUIRE(c4310.vel_max == 30.0);
  REQUIRE(c4310.torque_max == 10.0);

  auto c4340 = get_motor_constants(MotorType::kDM4340);
  REQUIRE(c4340.vel_max == 10.0);
  REQUIRE(c4340.torque_max == 28.0);

  auto c6248 = get_motor_constants(MotorType::kDM6248);
  REQUIRE(c6248.vel_max == 20.0);
  REQUIRE(c6248.torque_max == 120.0);

  auto c3507 = get_motor_constants(MotorType::kDM3507);
  REQUIRE(c3507.vel_max == 50.0);
  REQUIRE(c3507.torque_max == 5.0);
}
