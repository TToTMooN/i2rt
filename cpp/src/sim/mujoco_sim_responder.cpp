#ifdef I2RT_HAS_MUJOCO

#include "i2rt_rt/mujoco_sim_responder.hpp"
#include "i2rt_rt/sim_backend.hpp"

#include <cstring>
#include <memory>

namespace i2rt_rt {

SimulatedTransport::Responder make_mujoco_responder(
    const std::string& mjcf_path,
    const std::vector<uint8_t>& can_ids,
    const std::vector<MotorType>& types,
    const std::vector<TransmissionParams>& transmission,
    double servo_dt,
    int substeps) {

  // Create the MuJoCo backend (shared state captured by the lambda).
  auto backend = std::make_shared<MujocoSimBackend>(
      mjcf_path, can_ids, types, transmission, substeps);

  uint32_t n = static_cast<uint32_t>(can_ids.size());

  // Track how many commands we've received this cycle.
  // After all motors are commanded, step MuJoCo.
  auto cmd_count = std::make_shared<uint32_t>(0);

  return [backend, n, cmd_count, servo_dt](const CanFrame& cmd) -> std::vector<CanFrame> {
    // Find which motor this command is for.
    int idx = -1;
    for (uint32_t i = 0; i < n; ++i) {
      if (backend->can_id(i) == cmd.id) { idx = static_cast<int>(i); break; }
    }
    if (idx < 0) return {};

    // Process the command (decode MIT, update motor state).
    uint8_t response_data[8] = {};
    uint16_t response_id = 0;
    bool has_response = backend->process_command(
        static_cast<uint32_t>(idx), cmd.data.data(), cmd.dlc,
        response_data, response_id);

    (*cmd_count)++;

    // After all motors have been commanded, step physics.
    if (*cmd_count >= n) {
      backend->step(servo_dt);
      *cmd_count = 0;
    }

    if (!has_response) return {};

    CanFrame fb;
    fb.id = response_id;
    fb.dlc = 8;
    std::memcpy(fb.data.data(), response_data, 8);
    return {fb};
  };
}

}  // namespace i2rt_rt

#endif  // I2RT_HAS_MUJOCO
