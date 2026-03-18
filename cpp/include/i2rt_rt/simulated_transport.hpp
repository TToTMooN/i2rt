#pragma once

#include <deque>
#include <functional>
#include <mutex>

#include "i2rt_rt/transport.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// Simulated transport — in-process CAN bus for testing without hardware/vcan.
//
// A responder callback is called for each sent frame and can enqueue
// response frames that will be returned by subsequent receive() calls.
// ---------------------------------------------------------------------------
class SimulatedTransport final : public Transport {
 public:
  /// Responder signature: given a sent frame, return zero or more response frames.
  using Responder = std::function<std::vector<CanFrame>(const CanFrame&)>;

  explicit SimulatedTransport(Responder responder = nullptr);
  ~SimulatedTransport() override = default;

  TransportResult open() override;
  void close() override;
  TransportResult send(const CanFrame& frame) override;
  std::optional<CanFrame> receive(double timeout_sec) override;
  bool is_open() const noexcept override;

  /// Set or replace the responder callback.
  void set_responder(Responder responder);

  /// Get the number of frames sent since open.
  size_t frames_sent() const noexcept;

 private:
  Responder responder_;
  std::deque<CanFrame> rx_queue_;
  mutable std::mutex mutex_;
  bool open_ = false;
  size_t sent_count_ = 0;
};

}  // namespace i2rt_rt
