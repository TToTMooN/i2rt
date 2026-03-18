#pragma once

#include <memory>
#include <span>
#include <string>
#include <cstdint>

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// MujocoPlant — standalone MuJoCo robot simulation.
//
// Loads an MJCF model and runs forward dynamics. All interaction is in
// JOINT space (not motor space — transmission happens outside).
//
// Not RT-safe: allocates at construction. After init, Step/GetState are
// allocation-free.
// ---------------------------------------------------------------------------
class MujocoPlant {
 public:
  /// Load a MuJoCo model from an MJCF XML file.
  /// Throws std::runtime_error if the model cannot be loaded.
  explicit MujocoPlant(const std::string& mjcf_path);
  ~MujocoPlant();

  // Non-copyable.
  MujocoPlant(const MujocoPlant&) = delete;
  MujocoPlant& operator=(const MujocoPlant&) = delete;

  /// Reset the simulation to the initial state (qpos0, zero velocity).
  void reset();

  /// Apply joint-space torques and step the simulation.
  /// `tau` is in joint space, length = nv.
  /// `dt` is the total timestep. Internally runs `n_substeps` sub-steps.
  void step(std::span<const double> tau, double dt, int n_substeps = 4);

  /// Read current joint positions (length = nq).
  std::span<const double> qpos() const;

  /// Read current joint velocities (length = nv).
  std::span<const double> qvel() const;

  /// Read actuator forces / inverse dynamics (length = nv).
  /// Available after step().
  std::span<const double> qfrc_actuator() const;

  /// Number of position DOFs.
  uint32_t nq() const noexcept;

  /// Number of velocity DOFs (= nv, for hinge joints nv == nq).
  uint32_t nv() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace i2rt_rt
