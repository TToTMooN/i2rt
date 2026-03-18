#include "i2rt_rt/dm_frame_codec.hpp"

namespace i2rt_rt {

void dm_mit_encode(
    std::array<uint8_t, 8>& data,
    double pos, double vel, double kp, double kd, double torque,
    const MotorConstants& c) noexcept {

  uint32_t pos_u = float_to_uint(pos, c.pos_min, c.pos_max, 16);
  uint32_t vel_u = float_to_uint(vel, c.vel_min, c.vel_max, 12);
  uint32_t kp_u  = float_to_uint(kp,  c.kp_min,  c.kp_max,  12);
  uint32_t kd_u  = float_to_uint(kd,  c.kd_min,  c.kd_max,  12);
  uint32_t tor_u = float_to_uint(torque, c.torque_min, c.torque_max, 12);

  // Bit packing — matches Python dm_driver.py set_control() exactly.
  data[0] = static_cast<uint8_t>((pos_u >> 8) & 0xFF);
  data[1] = static_cast<uint8_t>(pos_u & 0xFF);
  data[2] = static_cast<uint8_t>((vel_u >> 4) & 0xFF);
  data[3] = static_cast<uint8_t>(((vel_u & 0xF) << 4) | (kp_u >> 8));
  data[4] = static_cast<uint8_t>(kp_u & 0xFF);
  data[5] = static_cast<uint8_t>((kd_u >> 4) & 0xFF);
  data[6] = static_cast<uint8_t>(((kd_u & 0xF) << 4) | (tor_u >> 8));
  data[7] = static_cast<uint8_t>(tor_u & 0xFF);
}

DmFeedback dm_feedback_decode(
    const std::array<uint8_t, 8>& data,
    uint16_t arbitration_id,
    const MotorConstants& c) noexcept {

  DmFeedback fb;

  // Motor ID: arbitration_id - 16 (p16 receive mode)
  fb.motor_id = static_cast<uint8_t>(arbitration_id > 16 ? arbitration_id - 16 : arbitration_id);

  // Error code in upper nibble of byte 0
  fb.error = static_cast<MotorErrorCode>((data[0] & 0xF0) >> 4);

  // Position: 16-bit from bytes 1-2
  uint32_t p_int = (static_cast<uint32_t>(data[1]) << 8) | data[2];
  fb.position = uint_to_float(p_int, c.pos_min, c.pos_max, 16);

  // Velocity: 12-bit from bytes 3-4
  uint32_t v_int = (static_cast<uint32_t>(data[3]) << 4) | (data[4] >> 4);
  fb.velocity = uint_to_float(v_int, c.vel_min, c.vel_max, 12);

  // Torque: 12-bit from bytes 4-5
  uint32_t t_int = (static_cast<uint32_t>(data[4] & 0xF) << 8) | data[5];
  fb.torque = uint_to_float(t_int, c.torque_min, c.torque_max, 12);

  // Temperatures
  fb.temp_mos = static_cast<double>(data[6]);
  fb.temp_rotor = static_cast<double>(data[7]);

  return fb;
}

}  // namespace i2rt_rt
