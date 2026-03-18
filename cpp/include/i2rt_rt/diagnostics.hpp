#pragma once

#include <atomic>
#include <cstdint>

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// Runtime diagnostics — atomic counters readable from any thread.
// ---------------------------------------------------------------------------
struct Diagnostics {
  std::atomic<uint64_t> loop_count{0};
  std::atomic<uint64_t> command_count{0};
  std::atomic<uint64_t> state_count{0};
  std::atomic<uint64_t> timeout_count{0};
  std::atomic<uint64_t> overrun_count{0};   // loop took > 2x period
  std::atomic<uint64_t> stale_cmd_count{0}; // watchdog triggered

  // Timing (nanoseconds as integers for atomicity)
  std::atomic<int64_t> last_loop_ns{0};
  std::atomic<int64_t> max_loop_ns{0};
  std::atomic<int64_t> mean_loop_ns{0};

  void reset() noexcept {
    loop_count = 0;
    command_count = 0;
    state_count = 0;
    timeout_count = 0;
    overrun_count = 0;
    stale_cmd_count = 0;
    last_loop_ns = 0;
    max_loop_ns = 0;
    mean_loop_ns = 0;
  }
};

// Snapshot for Python (copyable, no atomics).
struct DiagnosticsSnapshot {
  uint64_t loop_count = 0;
  uint64_t command_count = 0;
  uint64_t state_count = 0;
  uint64_t timeout_count = 0;
  uint64_t overrun_count = 0;
  uint64_t stale_cmd_count = 0;
  double last_loop_ms = 0.0;
  double max_loop_ms = 0.0;
  double mean_loop_ms = 0.0;
};

inline DiagnosticsSnapshot snapshot(const Diagnostics& d) noexcept {
  DiagnosticsSnapshot s;
  s.loop_count = d.loop_count.load(std::memory_order_relaxed);
  s.command_count = d.command_count.load(std::memory_order_relaxed);
  s.state_count = d.state_count.load(std::memory_order_relaxed);
  s.timeout_count = d.timeout_count.load(std::memory_order_relaxed);
  s.overrun_count = d.overrun_count.load(std::memory_order_relaxed);
  s.stale_cmd_count = d.stale_cmd_count.load(std::memory_order_relaxed);
  s.last_loop_ms = d.last_loop_ns.load(std::memory_order_relaxed) / 1e6;
  s.max_loop_ms = d.max_loop_ns.load(std::memory_order_relaxed) / 1e6;
  s.mean_loop_ms = d.mean_loop_ns.load(std::memory_order_relaxed) / 1e6;
  return s;
}

}  // namespace i2rt_rt
