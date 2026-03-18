#pragma once

#include <atomic>
#include <array>
#include <cstdint>

namespace i2rt_rt {

// ---------------------------------------------------------------------------
// Triple buffer — single-producer single-consumer (SPSC), lock-free.
//
// Writer always writes to a free slot, then atomically publishes it.
// Reader atomically grabs the latest published slot.
// No blocking, no torn reads, no mutex, no heap allocation.
//
// Memory ordering: acq_rel on the atomic exchange of `latest_`.
// - publish(): writer's stores to buffer happen-before the exchange (release),
//   so the reader sees a fully written buffer after acquiring.
// - read(): reader's exchange acquires the latest index, ensuring it reads
//   the buffer the writer finished writing before publish().
// - write_idx_ and read_idx_ are thread-local (only accessed by their owner),
//   so no ordering is needed for them.
// ---------------------------------------------------------------------------
template <typename T>
class TripleBuffer {
 public:
  TripleBuffer() = default;

  /// Initialize all three slots with the same value.
  explicit TripleBuffer(const T& init) : buffers_{init, init, init} {}

  /// Reset all three slots to the given value.
  void reset(const T& val) noexcept {
    buffers_[0] = val;
    buffers_[1] = val;
    buffers_[2] = val;
    write_idx_ = 0;
    read_idx_ = 1;
    latest_.store(2, std::memory_order_relaxed);
  }

  /// Writer: get a reference to write into. Call publish() when done.
  T& write_buffer() noexcept { return buffers_[write_idx_]; }

  /// Writer: atomically swap the write buffer with the "latest" slot.
  void publish() noexcept {
    // Swap write index with the shared "latest" index.
    uint8_t old_latest = latest_.exchange(write_idx_, std::memory_order_acq_rel);
    write_idx_ = old_latest;
  }

  /// Reader: atomically grab the latest published data.
  const T& read() noexcept {
    // Swap read index with the shared "latest" index.
    uint8_t old_latest = latest_.exchange(read_idx_, std::memory_order_acq_rel);
    read_idx_ = old_latest;
    return buffers_[read_idx_];
  }

  /// Reader: peek at the current read buffer without swapping.
  const T& peek() const noexcept { return buffers_[read_idx_]; }

 private:
  std::array<T, 3> buffers_{};
  // Indices: writer owns write_idx_, reader owns read_idx_, latest_ is shared.
  uint8_t write_idx_ = 0;
  uint8_t read_idx_ = 1;
  std::atomic<uint8_t> latest_{2};
};

}  // namespace i2rt_rt
