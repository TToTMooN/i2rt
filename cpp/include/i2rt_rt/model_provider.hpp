#pragma once

#include <span>

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// ModelProvider interface — provides gravity torques (and later mass/coriolis).
// ---------------------------------------------------------------------------
class ModelProvider {
 public:
  virtual ~ModelProvider() = default;

  /// Compute gravity compensation torques for a given joint configuration.
  /// `q` is a span of joint positions (length = n_joints).
  /// `gravity_out` is a pre-allocated output span for the gravity torques.
  virtual void gravity(std::span<const double> q, std::span<double> gravity_out) = 0;

  /// Number of joints this model supports.
  virtual uint32_t n_joints() const noexcept = 0;
};

// ---------------------------------------------------------------------------
// NullModelProvider — returns zero gravity torques (for testing).
// ---------------------------------------------------------------------------
class NullModelProvider final : public ModelProvider {
 public:
  explicit NullModelProvider(uint32_t n_joints) : n_joints_(n_joints) {}

  void gravity(std::span<const double> /*q*/, std::span<double> gravity_out) override {
    for (auto& g : gravity_out) g = 0.0;
  }

  uint32_t n_joints() const noexcept override { return n_joints_; }

 private:
  uint32_t n_joints_;
};

}  // namespace i2rt_rt
