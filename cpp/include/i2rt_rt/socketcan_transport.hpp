#pragma once

#include <string>
#include <vector>

#include "i2rt_rt/transport.hpp"

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// SocketCAN transport — Linux SocketCAN interface.
// ---------------------------------------------------------------------------
class SocketCanTransport final : public Transport {
 public:
  /// Construct with CAN interface name (e.g. "can0", "vcan0").
  explicit SocketCanTransport(std::string channel);
  ~SocketCanTransport() override;

  // Non-copyable, movable.
  SocketCanTransport(const SocketCanTransport&) = delete;
  SocketCanTransport& operator=(const SocketCanTransport&) = delete;
  SocketCanTransport(SocketCanTransport&& other) noexcept;
  SocketCanTransport& operator=(SocketCanTransport&& other) noexcept;

  TransportResult open() override;
  void close() override;
  TransportResult send(const CanFrame& frame) override;
  std::optional<CanFrame> receive(double timeout_sec) override;
  bool is_open() const noexcept override;

  /// Set CAN ID receive filters. Only frames matching these IDs will be received.
  /// Must be called after open(). If empty, all frames are accepted.
  TransportResult set_receive_filters(const std::vector<uint32_t>& accept_ids);

  const std::string& channel() const noexcept { return channel_; }

 private:
  std::string channel_;
  int socket_fd_ = -1;
};

}  // namespace i2rt_rt
