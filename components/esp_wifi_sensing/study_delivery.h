#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

namespace esphome { namespace esp_wifi_sensing {
// Main-loop only; independent of CSI, pings and detector state. At most four
// frozen reports in RAM (24 hours), with five-minute retry after failure.
class StudyDelivery {
 public:
  static constexpr size_t kCapacity = 4;
  static constexpr uint32_t kRetryMs = 5U * 60U * 1000U;
  static uint32_t slot(uint32_t year, uint32_t month, uint32_t day, uint32_t hour) {
    return year * 100000U + month * 1000U + day * 10U + hour / 6U;
  }
  bool needs_capture(uint32_t current, uint32_t acknowledged) const {
    return current > acknowledged && current > last_enqueued_;
  }
  bool full() const { return count_ == kCapacity; }
  bool enqueue(uint32_t current, uint32_t acknowledged, std::string body) {
    if (!needs_capture(current, acknowledged) || full()) return false;
    queue_[(head_ + count_) % kCapacity] = {current, std::move(body)};
    ++count_;
    last_enqueued_ = current;
    return true;
  }
  bool begin(uint32_t now) {
    if (!count_ || in_flight_ || (retry_ && uint32_t(now - failed_at_) < kRetryMs)) return false;
    in_flight_ = true;
    return true;
  }
  uint32_t current_slot() const { return count_ ? queue_[head_].slot : 0U; }
  const std::string &body() const { return queue_[head_].body; }
  // Return the confirmed slot only for a successful in-flight submission.
  uint32_t complete(bool success, uint32_t now) {
    if (!in_flight_ || !count_) return 0;
    in_flight_ = false;
    retry_ = !success;
    if (!success) { failed_at_ = now; return 0; }
    const uint32_t ack = queue_[head_].slot;
    queue_[head_] = {};
    head_ = (head_ + 1U) % kCapacity;
    --count_;
    return ack;
  }
 private:
  struct Entry { uint32_t slot{0}; std::string body; };
  std::array<Entry, kCapacity> queue_{};
  size_t head_{0}, count_{0};
  uint32_t last_enqueued_{0}, failed_at_{0};
  bool in_flight_{false}, retry_{false};
};
} }
