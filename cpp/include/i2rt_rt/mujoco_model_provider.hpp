#pragma once

#include <memory>
#include <string>
#include <vector>

#include "i2rt_rt/model_provider.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// MujocoModelProvider — loads an MJCF XML and provides gravity torques.
//
// All buffers are preallocated at construction. No allocations in gravity().
// Uses mj_inverse with zero velocity and acceleration to compute gravity
// compensation torques, matching the Python MuJoCoKDL path.
// ---------------------------------------------------------------------------
class MujocoModelProvider final : public ModelProvider {
 public:
  /// Load a MuJoCo model from an XML file path.
  /// Throws std::runtime_error if the model cannot be loaded.
  explicit MujocoModelProvider(const std::string& xml_path);
  ~MujocoModelProvider() override;

  // Non-copyable.
  MujocoModelProvider(const MujocoModelProvider&) = delete;
  MujocoModelProvider& operator=(const MujocoModelProvider&) = delete;

  void gravity(std::span<const double> q, std::span<double> gravity_out) override;
  uint32_t n_joints() const noexcept override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace i2rt_rt
