#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// CAN frame — lightweight POD for an 8-byte classic CAN frame.
// ---------------------------------------------------------------------------
struct CanFrame {
  uint32_t id = 0;
  std::array<uint8_t, 8> data{};
  uint8_t dlc = 8;
  bool is_extended = false;
};

// ---------------------------------------------------------------------------
// Transport errors
// ---------------------------------------------------------------------------
enum class TransportError : uint8_t {
  kNone = 0,
  kTimeout,
  kSocketError,
  kSendFailed,
  kReceiveFailed,
  kNotConnected,
};

struct TransportResult {
  TransportError error = TransportError::kNone;
  std::string detail;

  bool ok() const noexcept { return error == TransportError::kNone; }

  static TransportResult success() { return {}; }
  static TransportResult fail(TransportError e, std::string msg = "") {
    return {e, std::move(msg)};
  }
};

// ---------------------------------------------------------------------------
// Transport interface — abstract base for CAN transports.
// ---------------------------------------------------------------------------
class Transport {
 public:
  virtual ~Transport() = default;

  /// Open the transport. Returns error on failure.
  virtual TransportResult open() = 0;

  /// Close the transport.
  virtual void close() = 0;

  /// Send a CAN frame. Returns error on failure.
  virtual TransportResult send(const CanFrame& frame) = 0;

  /// Receive a CAN frame with timeout. Returns nullopt on timeout.
  virtual std::optional<CanFrame> receive(double timeout_sec) = 0;

  /// Check if the transport is currently open.
  virtual bool is_open() const noexcept = 0;
};

}  // namespace i2rt_rt
