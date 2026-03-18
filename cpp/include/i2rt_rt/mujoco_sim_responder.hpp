#pragma once

#ifdef I2RT_HAS_MUJOCO

#include <memory>
#include <string>
#include <vector>

#include "i2rt_rt/simulated_transport.hpp"
#include "i2rt_rt/types.hpp"

namespace i2rt_rt {

struct TransmissionParams;

/// Create a SimulatedTransport responder backed by MuJoCo physics.
///
/// The responder:
/// - Receives MIT command frames (motor space)
/// - Computes motor PD torque (same as real DM motor firmware)
/// - Transforms motor torque → joint torque via transmission
/// - Steps MuJoCo physics
/// - Transforms joint state → motor feedback
/// - Returns feedback frames
///
/// All in-process. No sockets. No timing jitter.
SimulatedTransport::Responder make_mujoco_responder(
    const std::string& mjcf_path,
    const std::vector<uint8_t>& can_ids,
    const std::vector<MotorType>& types,
    const std::vector<TransmissionParams>& transmission,
    double servo_dt = 0.004,   // 250 Hz
    int substeps = 10);       // PD at 2.5 kHz (10 substeps * 250 Hz)

}  // namespace i2rt_rt

#endif  // I2RT_HAS_MUJOCO
