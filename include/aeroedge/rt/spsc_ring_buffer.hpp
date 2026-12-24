#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

namespace aeroedge::rt {

// Cache-line-aligned, wait-free/lock-free Single-Producer Single-Consumer (SPSC)
// bounded ring buffer with zero dynamic memory allocation.
//
// False sharing is prevented by placing producer indices (head_, cached_tail_)
// and consumer indices (tail_, cached_head_) on distinct 64-byte cache lines.
template <typename T, std::size_t Capacity>
class SpscRingBuffer {
  static_assert(Capacity >= 2 && ((Capacity & (Capacity - 1)) == 0),
                "SpscRingBuffer Capacity must be a power of two >= 2");
  static_assert(std::is_trivially_copyable_v<T>,
                "SpscRingBuffer requires trivially copyable element type");

 public:
  static constexpr std::size_t kCapacity = Capacity;
  static constexpr std::size_t kMask = Capacity - 1;

  SpscRingBuffer() = default;
  SpscRingBuffer(const SpscRingBuffer&) = delete;
  SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

  // Producer-only: returns false if full. Zero allocations, wait-free.
  [[nodiscard]] bool TryPush(const T& item) noexcept {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t next = (head + 1U) & kMask;
    if (next == cached_tail_) {
      cached_tail_ = tail_.load(std::memory_order_acquire);
      if (next == cached_tail_) {
        return false;
      }
    }
    buffer_[head] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  // Consumer-only: returns false if empty. Zero allocations, wait-free.
  [[nodiscard]] bool TryPop(T& out) noexcept {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == cached_head_) {
      cached_head_ = head_.load(std::memory_order_acquire);
      if (tail == cached_head_) {
        return false;
      }
    }
    out = buffer_[tail];
    tail_.store((tail + 1U) & kMask, std::memory_order_release);
    return true;
  }

  [[nodiscard]] std::size_t ApproxSize() const noexcept {
    const std::size_t h = head_.load(std::memory_order_acquire);
    const std::size_t t = tail_.load(std::memory_order_acquire);
    return (h - t) & kMask;
  }

  void Reset() noexcept {
    head_.store(0, std::memory_order_relaxed);
    tail_.store(0, std::memory_order_relaxed);
    cached_head_ = 0;
    cached_tail_ = 0;
  }

 private:
  static constexpr std::size_t kCacheLine = 64;

  // Producer-owned cache line
  alignas(kCacheLine) std::atomic<std::size_t> head_{0};
  std::size_t cached_tail_{0};

  // Consumer-owned cache line
  alignas(kCacheLine) std::atomic<std::size_t> tail_{0};
  std::size_t cached_head_{0};

  // Preallocated storage
  alignas(kCacheLine) std::array<T, Capacity> buffer_{};
};

}  // namespace aeroedge::rt
