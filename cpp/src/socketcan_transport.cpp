#include "i2rt_rt/socketcan_transport.hpp"

#include <cerrno>
#include <cstring>
#include <utility>

#ifdef __linux__
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace i2rt_rt {

SocketCanTransport::SocketCanTransport(std::string channel)
    : channel_(std::move(channel)) {}

SocketCanTransport::~SocketCanTransport() { close(); }

SocketCanTransport::SocketCanTransport(SocketCanTransport&& other) noexcept
    : channel_(std::move(other.channel_)), socket_fd_(other.socket_fd_) {
  other.socket_fd_ = -1;
}

SocketCanTransport& SocketCanTransport::operator=(SocketCanTransport&& other) noexcept {
  if (this != &other) {
    close();
    channel_ = std::move(other.channel_);
    socket_fd_ = other.socket_fd_;
    other.socket_fd_ = -1;
  }
  return *this;
}

TransportResult SocketCanTransport::open() {
#ifndef __linux__
  return TransportResult::fail(TransportError::kSocketError, "SocketCAN only supported on Linux");
#else
  if (socket_fd_ >= 0) {
    return TransportResult::success();  // already open
  }

  socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    return TransportResult::fail(
        TransportError::kSocketError,
        std::string("socket() failed: ") + std::strerror(errno));
  }

  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, channel_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    int saved = errno;
    ::close(socket_fd_);
    socket_fd_ = -1;
    return TransportResult::fail(
        TransportError::kSocketError,
        std::string("ioctl(SIOCGIFINDEX) failed for '") + channel_ + "': " + std::strerror(saved));
  }

  struct sockaddr_can addr {};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  // On vcan, loopback must stay ENABLED for inter-process communication.
  // Instead, we disable receiving our OWN messages — this filters out the
  // echoed command frames while still allowing the sim server to see them.
  int recv_own = 0;
  ::setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &recv_own, sizeof(recv_own));

  if (::bind(socket_fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
    int saved = errno;
    ::close(socket_fd_);
    socket_fd_ = -1;
    return TransportResult::fail(
        TransportError::kSocketError,
        std::string("bind() failed: ") + std::strerror(saved));
  }

  return TransportResult::success();
#endif
}

void SocketCanTransport::close() {
#ifdef __linux__
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
#endif
}

TransportResult SocketCanTransport::send(const CanFrame& frame) {
#ifndef __linux__
  return TransportResult::fail(TransportError::kSocketError, "SocketCAN only on Linux");
#else
  if (socket_fd_ < 0) {
    return TransportResult::fail(TransportError::kNotConnected, "socket not open");
  }

  struct can_frame cf {};
  cf.can_id = frame.id;
  if (frame.is_extended) {
    cf.can_id |= CAN_EFF_FLAG;
  }
  cf.can_dlc = frame.dlc;
  std::memcpy(cf.data, frame.data.data(), std::min<size_t>(frame.dlc, 8));

  ssize_t nbytes = ::write(socket_fd_, &cf, sizeof(cf));
  if (nbytes != sizeof(cf)) {
    return TransportResult::fail(
        TransportError::kSendFailed,
        std::string("write() failed: ") + std::strerror(errno));
  }

  return TransportResult::success();
#endif
}

std::optional<CanFrame> SocketCanTransport::receive(double timeout_sec) {
#ifndef __linux__
  return std::nullopt;
#else
  if (socket_fd_ < 0) {
    return std::nullopt;
  }

  // Use poll() for timeout support.
  struct pollfd pfd {};
  pfd.fd = socket_fd_;
  pfd.events = POLLIN;

  int timeout_ms = static_cast<int>(timeout_sec * 1000.0);
  if (timeout_ms < 0) timeout_ms = -1;  // infinite

  int ret = ::poll(&pfd, 1, timeout_ms);
  if (ret <= 0) {
    return std::nullopt;  // timeout or error
  }

  struct can_frame cf {};
  ssize_t nbytes = ::read(socket_fd_, &cf, sizeof(cf));
  if (nbytes != sizeof(cf)) {
    return std::nullopt;
  }

  CanFrame frame;
  frame.id = cf.can_id & CAN_EFF_MASK;
  frame.is_extended = (cf.can_id & CAN_EFF_FLAG) != 0;
  frame.dlc = cf.can_dlc;
  std::memcpy(frame.data.data(), cf.data, std::min<size_t>(cf.can_dlc, 8));

  return frame;
#endif
}

TransportResult SocketCanTransport::set_receive_filters(const std::vector<uint32_t>& accept_ids) {
#ifndef __linux__
  return TransportResult::fail(TransportError::kSocketError, "SocketCAN only on Linux");
#else
  if (socket_fd_ < 0) {
    return TransportResult::fail(TransportError::kNotConnected, "socket not open");
  }

  if (accept_ids.empty()) {
    // Clear filters — accept all.
    ::setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0);
    return TransportResult::success();
  }

  std::vector<struct can_filter> filters;
  filters.reserve(accept_ids.size());
  for (auto id : accept_ids) {
    struct can_filter f{};
    f.can_id = id;
    f.can_mask = CAN_SFF_MASK;  // exact match for standard frames
    filters.push_back(f);
  }

  if (::setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER,
                    filters.data(), filters.size() * sizeof(struct can_filter)) < 0) {
    return TransportResult::fail(
        TransportError::kSocketError,
        std::string("setsockopt(CAN_RAW_FILTER) failed: ") + std::strerror(errno));
  }

  return TransportResult::success();
#endif
}

bool SocketCanTransport::is_open() const noexcept {
  return socket_fd_ >= 0;
}

}  // namespace i2rt_rt
