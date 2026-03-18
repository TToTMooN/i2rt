#include "i2rt_rt/sim_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <mujoco/mujoco.h>

#include "i2rt_rt/dm_frame_codec.hpp"

namespace i2rt_rt {

// ===========================================================================
// SimpleSimBackend
// ===========================================================================

SimpleSimBackend::SimpleSimBackend(const std::vector<uint8_t>& can_ids,
                                   const std::vector<MotorType>& types) {
  motors_.reserve(can_ids.size());
  for (size_t i = 0; i < can_ids.size(); ++i) {
    motors_.emplace_back(can_ids[i], types[i]);
  }
}

bool SimpleSimBackend::process_command(uint32_t idx, const uint8_t* data, uint8_t dlc,
                                       uint8_t* response_data, uint16_t& response_id) {
  if (idx >= motors_.size()) return false;
  return motors_[idx].process_command(data, dlc, response_data, response_id);
}

void SimpleSimBackend::step(double dt) {
  for (auto& m : motors_) m.step(dt);
}

uint32_t SimpleSimBackend::n_motors() const noexcept {
  return static_cast<uint32_t>(motors_.size());
}

uint8_t SimpleSimBackend::can_id(uint32_t idx) const noexcept {
  return motors_[idx].can_id();
}

// ===========================================================================
// MujocoSimBackend
// ===========================================================================

struct MujocoSimBackend::PlantImpl {
  mjModel* model = nullptr;
  mjData* data = nullptr;

  ~PlantImpl() {
    if (data) mj_deleteData(data);
    if (model) mj_deleteModel(model);
  }
};

MujocoSimBackend::MujocoSimBackend(
    const std::string& mjcf_path,
    const std::vector<uint8_t>& can_ids,
    const std::vector<MotorType>& types,
    const std::vector<TransmissionParams>& transmission,
    int substeps)
    : substeps_(substeps), plant_(std::make_unique<PlantImpl>()) {

  if (can_ids.size() != types.size() || can_ids.size() != transmission.size()) {
    throw std::runtime_error("MujocoSimBackend: can_ids, types, transmission must have same size");
  }

  // Load MuJoCo model.
  char error_buf[1024] = {0};
  plant_->model = mj_loadXML(mjcf_path.c_str(), nullptr, error_buf, sizeof(error_buf));
  if (!plant_->model) {
    throw std::runtime_error(
        "MujocoSimBackend: failed to load '" + mjcf_path + "': " + error_buf);
  }
  plant_->data = mj_makeData(plant_->model);
  if (!plant_->data) {
    throw std::runtime_error("MujocoSimBackend: failed to create mjData");
  }

  // Set gravity.
  plant_->model->opt.gravity[0] = 0.0;
  plant_->model->opt.gravity[1] = 0.0;
  plant_->model->opt.gravity[2] = -9.81;

  // Disable self-collision. The MJCF model can have geoms that collide at the
  // default pose, generating huge constraint forces that fight the motor PD.
  // Real hardware doesn't have this problem (no self-collision detection).
  for (int g = 0; g < plant_->model->ngeom; ++g) {
    plant_->model->geom_contype[g] = 0;
    plant_->model->geom_conaffinity[g] = 0;
  }

  // Add minimum inertia floor for massless bodies (e.g. no_gripper link_6).
  for (int b = 1; b < plant_->model->nbody; ++b) {
    if (plant_->model->body_mass[b] < 1e-6) {
      plant_->model->body_mass[b] = 0.01;
      for (int j = 0; j < 3; ++j)
        plant_->model->body_inertia[3 * b + j] = 1e-5;
    }
  }

  // Initialize per-motor state.
  uint32_t n = static_cast<uint32_t>(can_ids.size());
  motors_.resize(n);
  for (uint32_t i = 0; i < n; ++i) {
    motors_[i].can_id = can_ids[i];
    motors_[i].type = types[i];
    motors_[i].constants = get_motor_constants(types[i]);
    motors_[i].transmission = transmission[i];
  }

  // Sync initial state from MuJoCo.
  mj_forward(plant_->model, plant_->data);
  sync_state_from_mujoco();
}

MujocoSimBackend::~MujocoSimBackend() = default;

bool MujocoSimBackend::process_command(uint32_t idx, const uint8_t* data, uint8_t dlc,
                                        uint8_t* response_data, uint16_t& response_id) {
  if (idx >= motors_.size() || dlc < 8) return false;

  auto& m = motors_[idx];
  response_id = m.can_id + 16;  // p16 receive mode

  // Check for special commands.
  bool is_special = true;
  for (int i = 0; i < 7; ++i) {
    if (data[i] != 0xFF) { is_special = false; break; }
  }

  if (is_special) {
    uint8_t cmd_byte = data[7];
    switch (cmd_byte) {
      case 0xFC: m.enabled = true; break;   // Motor ON
      case 0xFD: m.enabled = false; break;  // Motor OFF
      case 0xFB: break;                     // Clear error
      case 0xFE: break;                     // Save zero (no-op in sim)
    }
    encode_feedback(m, response_data);
    return true;
  }

  // MIT command — decode in motor space.
  if (m.enabled) {
    const auto& c = m.constants;
    uint32_t pos_u = (static_cast<uint32_t>(data[0]) << 8) | data[1];
    uint32_t vel_u = (static_cast<uint32_t>(data[2]) << 4) | (data[3] >> 4);
    uint32_t kp_u  = (static_cast<uint32_t>(data[3] & 0xF) << 8) | data[4];
    uint32_t kd_u  = (static_cast<uint32_t>(data[5]) << 4) | (data[6] >> 4);
    uint32_t tor_u = (static_cast<uint32_t>(data[6] & 0xF) << 8) | data[7];

    m.cmd_pos    = uint_to_float(pos_u, c.pos_min, c.pos_max, 16);
    m.cmd_vel    = uint_to_float(vel_u, c.vel_min, c.vel_max, 12);
    m.cmd_kp     = uint_to_float(kp_u, c.kp_min, c.kp_max, 12);
    m.cmd_kd     = uint_to_float(kd_u, c.kd_min, c.kd_max, 12);
    m.cmd_tau_ff = uint_to_float(tor_u, c.torque_min, c.torque_max, 12);

    // Mark that we've received a real position-control MIT command.
    // Only count as "real" if there's nonzero kp or kd — meaning the user
    // wants to control position. Pure gravity comp (kp=0, kd=0, tau_ff only)
    // should hold the initial pose, not let the robot fall.
    // The runtime sends (0,0,0,0,0) during enable_motors just to read position,
    // and gravity comp sends (q, 0, 0, 0, tau_grav) — neither should start dynamics.
    if (m.cmd_kp > 0.01 || m.cmd_kd > 0.01) {
      m.has_received_mit = true;
    }
  }

  encode_feedback(m, response_data);
  return true;
}

void MujocoSimBackend::step(double dt) {
  auto* model = plant_->model;
  auto* mj_data = plant_->data;
  uint32_t nv = static_cast<uint32_t>(model->nv);
  uint32_t n = static_cast<uint32_t>(motors_.size());

  // 1. Compute motor PD torques (motor space), then transform to joint space.
  std::memset(mj_data->qfrc_applied, 0, sizeof(double) * nv);

  // Check if any motor has received a real MIT command.
  // Until then, freeze the plant (don't step MuJoCo) to prevent gravity collapse
  // during the runtime's enable_motors() zero-command probe.
  bool any_real_cmd = false;
  for (uint32_t i = 0; i < n; ++i) {
    if (motors_[i].has_received_mit) { any_real_cmd = true; break; }
  }

  if (!any_real_cmd) {
    // No real commands yet — hold initial pose, just sync state.
    sync_state_from_mujoco();
    return;
  }

  // Step MuJoCo with substeps. At EACH substep, recompute the motor PD
  // using the current MuJoCo state. This simulates the motor's internal
  // controller running at high frequency (real DM motors run PD at ~10kHz).
  double sub_dt = dt / substeps_;
  model->opt.timestep = sub_dt;

  for (int s = 0; s < substeps_; ++s) {
    // Read current state from MuJoCo into motor space.
    for (uint32_t i = 0; i < n && i < nv; ++i) {
      auto& m = motors_[i];
      if (i < static_cast<uint32_t>(model->nq))
        m.pos = mj_data->qpos[i] * m.transmission.direction + m.transmission.offset;
      if (i < nv)
        m.vel = mj_data->qvel[i] * m.transmission.direction;
    }

    // Compute motor PD and apply torques.
    std::memset(mj_data->qfrc_applied, 0, sizeof(double) * nv);
    for (uint32_t i = 0; i < n && i < nv; ++i) {
      auto& m = motors_[i];
      if (!m.enabled) continue;

      // Motor PD in motor space — same as real DM motor firmware.
      double tau_motor = m.cmd_kp * (m.cmd_pos - m.pos)
                       + m.cmd_kd * (m.cmd_vel - m.vel)
                       + m.cmd_tau_ff;

      tau_motor = std::clamp(tau_motor, m.constants.torque_min, m.constants.torque_max);

      double tau_joint = tau_motor * m.transmission.direction;
      mj_data->qfrc_applied[i] = tau_joint;
      m.torque = tau_motor;
    }

    mj_step(model, mj_data);
  }

  // Sync final state.
  sync_state_from_mujoco();
}

void MujocoSimBackend::sync_state_from_mujoco() {
  auto* mj_data = plant_->data;
  auto* model = plant_->model;
  uint32_t n = static_cast<uint32_t>(motors_.size());
  uint32_t nq = static_cast<uint32_t>(model->nq);
  uint32_t nv = static_cast<uint32_t>(model->nv);

  for (uint32_t i = 0; i < n; ++i) {
    auto& m = motors_[i];

    // Transform joint → motor state.
    // motor_pos = joint_pos * direction + offset
    // motor_vel = joint_vel * direction
    if (i < nq) {
      m.pos = mj_data->qpos[i] * m.transmission.direction + m.transmission.offset;
    }
    if (i < nv) {
      m.vel = mj_data->qvel[i] * m.transmission.direction;
    }
    // torque was already stored in motor space during the PD computation.
  }
}

void MujocoSimBackend::encode_feedback(const PerMotorState& m, uint8_t* data) const {
  const auto& c = m.constants;

  uint8_t error = m.enabled ? 0x1 : 0x0;

  // Clamp position to the motor's reportable range.
  double pos_clamped = std::clamp(m.pos, c.pos_min, c.pos_max);

  uint32_t p_int = float_to_uint(pos_clamped, c.pos_min, c.pos_max, 16);
  uint32_t v_int = float_to_uint(m.vel, c.vel_min, c.vel_max, 12);
  uint32_t t_int = float_to_uint(m.torque, c.torque_min, c.torque_max, 12);

  data[0] = (error << 4);
  data[1] = static_cast<uint8_t>((p_int >> 8) & 0xFF);
  data[2] = static_cast<uint8_t>(p_int & 0xFF);
  data[3] = static_cast<uint8_t>((v_int >> 4) & 0xFF);
  data[4] = static_cast<uint8_t>(((v_int & 0xF) << 4) | (t_int >> 8));
  data[5] = static_cast<uint8_t>(t_int & 0xFF);
  data[6] = 25;  // temp_mos (simulated)
  data[7] = 30;  // temp_rotor (simulated)
}

uint32_t MujocoSimBackend::n_motors() const noexcept {
  return static_cast<uint32_t>(motors_.size());
}

uint8_t MujocoSimBackend::can_id(uint32_t idx) const noexcept {
  return motors_[idx].can_id;
}

}  // namespace i2rt_rt
