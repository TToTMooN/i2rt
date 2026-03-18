#include "i2rt_rt/dm_motor_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "i2rt_rt/dm_frame_codec.hpp"

namespace i2rt_rt {

DmMotorModel::DmMotorModel(uint8_t can_id, MotorType type)
    : can_id_(can_id), type_(type), constants_(get_motor_constants(type)) {}

bool DmMotorModel::process_command(const uint8_t* data, uint8_t dlc,
                                    uint8_t* response_data, uint16_t& response_id) {
  if (dlc < 8) return false;

  response_id = can_id_ + 16;  // p16 receive mode

  // Check for special commands (bytes 0-6 all 0xFF).
  bool is_special = true;
  for (int i = 0; i < 7; ++i) {
    if (data[i] != 0xFF) { is_special = false; break; }
  }

  if (is_special) {
    uint8_t cmd_byte = data[7];
    switch (cmd_byte) {
      case 0xFC:  // Motor ON
        enabled_ = true;
        break;
      case 0xFD:  // Motor OFF
        enabled_ = false;
        velocity_ = 0.0;
        break;
      case 0xFB:  // Clear error
        break;
      case 0xFE:  // Save zero position
        position_ = 0.0;
        commanded_pos_ = 0.0;
        break;
      default:
        break;
    }
    encode_feedback(response_data);
    return true;
  }

  // MIT command — decode position target.
  if (enabled_) {
    uint32_t pos_u = (static_cast<uint32_t>(data[0]) << 8) | data[1];
    commanded_pos_ = uint_to_float(pos_u, constants_.pos_min, constants_.pos_max, 16);

    uint32_t vel_u = (static_cast<uint32_t>(data[2]) << 4) | (data[3] >> 4);
    double cmd_vel = uint_to_float(vel_u, constants_.vel_min, constants_.vel_max, 12);

    uint32_t tor_u = (static_cast<uint32_t>(data[6] & 0xF) << 8) | data[7];
    torque_ = uint_to_float(tor_u, constants_.torque_min, constants_.torque_max, 12);
  }

  encode_feedback(response_data);
  return true;
}

void DmMotorModel::step(double dt) {
  if (!enabled_) return;

  // Simple second-order dynamics: spring-damper toward commanded position.
  double pos_error = commanded_pos_ - position_;
  double accel = kPositionGain * pos_error - kDamping * velocity_;

  velocity_ += accel * dt;
  position_ += velocity_ * dt;

  // Clamp to position range.
  position_ = std::clamp(position_, constants_.pos_min, constants_.pos_max);
}

void DmMotorModel::encode_feedback(uint8_t* data) const {
  // Error code in upper nibble of byte 0.
  uint8_t error = enabled_ ? 0x1 : 0x0;

  uint32_t p_int = float_to_uint(position_, constants_.pos_min, constants_.pos_max, 16);
  uint32_t v_int = float_to_uint(velocity_, constants_.vel_min, constants_.vel_max, 12);
  uint32_t t_int = float_to_uint(torque_, constants_.torque_min, constants_.torque_max, 12);

  data[0] = (error << 4);
  data[1] = static_cast<uint8_t>((p_int >> 8) & 0xFF);
  data[2] = static_cast<uint8_t>(p_int & 0xFF);
  data[3] = static_cast<uint8_t>((v_int >> 4) & 0xFF);
  data[4] = static_cast<uint8_t>(((v_int & 0xF) << 4) | (t_int >> 8));
  data[5] = static_cast<uint8_t>(t_int & 0xFF);
  data[6] = static_cast<uint8_t>(temp_mos_);
  data[7] = static_cast<uint8_t>(temp_rotor_);
}

}  // namespace i2rt_rt
