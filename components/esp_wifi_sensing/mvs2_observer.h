#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "csi_parser.h"
#include "mvs_algorithm.h"
#include "csi_learning.h"
#include "csi_noise_learning.h"
#include "mvs2_priority.h"

namespace esphome {
namespace esp_wifi_sensing {

// Independent detector state, original MVS3 decision logic, read-only shared learning.
class Mvs2Observer {
 public:
  Mvs2Observer() { std::fill_n(previous_weights_, kBins, 1.0f); }
  void set_threshold(float threshold) { threshold_ = threshold; }
  void set_hold_time(uint32_t hold_ms) { hold_time_ms_ = hold_ms < kMinimumHoldMs ? kMinimumHoldMs : hold_ms; }
  MvsResult process(const ParsedCsiPacket &packet, uint32_t now_ms,
                    const CsiLearning &learning, const CsiNoiseLearning &noise);
  bool contrast_ready() const { return priority_.contrast_ready(); }
  bool motion_state() const { return motion_state_; }
  uint32_t last_motion_time() const { return last_motion_time_; }
  size_t observation_count() const { return total_observations_; }
  bool priority_active() const { return priority_.active(); }
  size_t priority_bin(size_t i) const { return priority_.top_bin(i); }
  size_t priority_count() const { return priority_.active_count(); }
  // The last confirmation route is kept even if the ON hold expires.
  // 0=none, 1=global 48-bin fallback, 2=global 70/30.
  uint8_t last_confirmation_route() const { return last_confirmation_route_; }
  // Cumulative counters, to be diffed by the ESPHome loop once per minute.
  uint32_t scored_observations() const { return scored_observations_; }
  uint32_t priority_metric_observations() const { return priority_metric_observations_; }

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
  // MVS3 observes/learns first. Use its pre-observation weights for this
  // decision, then copy newly committed weights for the NEXT observation.
  float previous_weights_[kBins]{};
  uint32_t last_revision_{0};
  float raw_energy_[kBins]{};
  Mvs2Priority priority_{};
  float normal_jitter_{0.0f};
  float priority_jitter_{0.0f};
  bool using_priority_metric_{false};
  uint8_t last_confirmation_route_{0};
  uint32_t scored_observations_{0}, priority_metric_observations_{0};
  uint32_t last_packet_ms_{0};
  bool packet_seen_{false};
  size_t last_packet_count_{0};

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
  bool have_previous_profile_{false};
  // Keep a separate quiet reference for the ordinary 48-bin metric.
  // Switching between 70/30 and fallback must never mix metric scales.
  float quiet_jitter_{0.02f};
  float normal_quiet_jitter_{0.02f};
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

