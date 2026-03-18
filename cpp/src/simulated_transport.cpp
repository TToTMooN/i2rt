#include "i2rt_rt/simulated_transport.hpp"

#include <utility>

namespace i2rt_rt {

SimulatedTransport::SimulatedTransport(Responder responder)
    : responder_(std::move(responder)) {}

TransportResult SimulatedTransport::open() {
  std::lock_guard lock(mutex_);
  open_ = true;
  sent_count_ = 0;
  rx_queue_.clear();
  return TransportResult::success();
}

void SimulatedTransport::close() {
  std::lock_guard lock(mutex_);
  open_ = false;
  rx_queue_.clear();
}

TransportResult SimulatedTransport::send(const CanFrame& frame) {
  std::lock_guard lock(mutex_);
  if (!open_) {
    return TransportResult::fail(TransportError::kNotConnected, "transport not open");
  }

  ++sent_count_;

  if (responder_) {
    auto responses = responder_(frame);
    for (auto& r : responses) {
      rx_queue_.push_back(std::move(r));
    }
  }

  return TransportResult::success();
}

std::optional<CanFrame> SimulatedTransport::receive(double /*timeout_sec*/) {
  std::lock_guard lock(mutex_);
  if (!open_ || rx_queue_.empty()) {
    return std::nullopt;
  }

  auto frame = rx_queue_.front();
  rx_queue_.pop_front();
  return frame;
}

bool SimulatedTransport::is_open() const noexcept {
  std::lock_guard lock(mutex_);
  return open_;
}

void SimulatedTransport::set_responder(Responder responder) {
  std::lock_guard lock(mutex_);
  responder_ = std::move(responder);
}

size_t SimulatedTransport::frames_sent() const noexcept {
  std::lock_guard lock(mutex_);
  return sent_count_;
}

}  // namespace i2rt_rt
