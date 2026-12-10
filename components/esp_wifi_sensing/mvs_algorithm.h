#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "csi_parser.h"

namespace esphome {
namespace esp_wifi_sensing {

struct MvsResult {
  bool ready{false};
  bool motion{false};
  float score{0.0f};
  bool observation_added{false};
  size_t observation_count{0};
};

// Private startup calibration per detector. The median resists short bursts
// without imposing a fixed absolute RF-noise cutoff on different rooms.
class MvsStartupCalibration {
 public:
  static constexpr uint32_t kMinSamples = 600;
  static constexpr uint32_t kMinDurationMs = 60000;

  void set_samples(uint32_t count) { required_ = std::max(count, kMinSamples); }
  bool ready() const { return ready_; }
  void discontinuity() {
    if (!ready_) { count_ = 0; next_ = 0; started_ = false; }
  }
  bool observe(float jitter, uint32_t now, float &reference) {
    if (ready_ || !std::isfinite(jitter) || jitter < 0.0f) return ready_;
    if (!started_) { started_ = true; first_ms_ = now; }
    samples_[next_] = jitter;
    next_ = (next_ + 1U) % kMinSamples;
    if (count_ < UINT32_MAX) ++count_;
    if (count_ < required_ ||
        static_cast<uint32_t>(now - first_ms_) < kMinDurationMs) return false;
    float *mid = samples_ + (kMinSamples - 1U) / 2U;
    std::nth_element(samples_, mid, samples_ + kMinSamples);
    reference = std::max(*mid, 0.003f);
    ready_ = true;
    return true;
  }
 private:
  float samples_[kMinSamples]{};
  uint32_t required_{kMinSamples}, count_{0}, next_{0}, first_ms_{0};
  bool started_{false}, ready_{false};
};

class MvsAlgorithm {
 public:
  void set_threshold(float threshold) { threshold_ = threshold; }
  void set_hold_time(uint32_t hold_ms) { hold_time_ms_ = hold_ms < kMinimumHoldMs ? kMinimumHoldMs : hold_ms; }
  MvsResult process(const ParsedCsiPacket &packet, uint32_t now_ms, bool pings_enabled = true);
  bool motion_state() const { return motion_state_; }
  uint32_t last_motion_time() const { return last_motion_time_; }
  size_t observation_count() const { return total_observations_; }

  static constexpr size_t kBins = 48;
  static constexpr size_t kMaxFilterWindow = 64;
  void set_filter_window(size_t count) { filter_window_ = count; clear_filter_(); }
  void set_filter_count(uint8_t count) { filter_count_ = count; clear_filter_(); }
  void set_update_interval(uint32_t ms) { update_interval_ms_ = ms; }
  void set_quiet_boot_samples(uint32_t count) { startup_.set_samples(count); }
  bool calibration_ready() const { return startup_.ready(); }
  void set_quiet_alpha(float alpha) { quiet_alpha_ = alpha; }
  void set_quiet_update_limit(float limit) { quiet_update_limit_ = limit; }
  static constexpr uint32_t kMinimumHoldMs = 120000;

 private:
  bool make_frame_(const ParsedCsiPacket &packet, float *frame) const;
  bool make_observation_(const float *frame, uint32_t now_ms, float *observation);
  float temporal_jitter_(const float *observation);
  bool update_filter_(bool above);
  void clear_filter_();

  float accumulator_[kBins]{};
  uint16_t accumulator_count_{0};
  bool timing_started_{false};
  uint32_t last_observation_ms_{0};
  size_t total_observations_{0};

  float previous_profile_[kBins]{};
  // Active CSI has a regular cadence; passive CSI can have long gaps.
  bool packet_seen_{false};
  bool last_pings_enabled_{true};
  uint32_t last_packet_ms_{0};
  size_t last_packet_count_{0};
  bool have_previous_profile_{false};
  float quiet_jitter_{0.02f};
  MvsStartupCalibration startup_{};

  bool filter_[kMaxFilterWindow]{};
  size_t filter_window_{8};
  uint8_t filter_count_{3};
  uint32_t update_interval_ms_{100};
  float quiet_alpha_{0.01f};
  float quiet_update_limit_{3.0f};
  size_t filter_next_{0};
  uint8_t filter_hits_{0};

  bool motion_state_{false};
  uint32_t last_motion_time_{0};
  float threshold_{9.5f};
  uint32_t hold_time_ms_{kMinimumHoldMs};
  float last_score_{0.0f};
};

}  // namespace esp_wifi_sensing
}  // namespace esphome
