#pragma once

#include <cstdint>
#include <atomic>
#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/log.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

#include "esp_wifi.h"
#include "ping/ping_sock.h"

#include "espidf_csi_driver.h"
#include "csi_pipeline.h"
#include "csi_packet.h"
#include "absolute_sum_algorithm.h"
#include "variance_algorithm.h"
#include "adaptive_baseline.h"
#include "mvs_algorithm.h"
#include "experimental_mvs_algorithm.h"
#include "mvs2_observer.h"
#include "csi_study_report.h"
#include "study_delivery.h"

namespace esphome {
namespace esp_wifi_sensing {

enum class CsiAlgorithm {
  ABSOLUTE_SUM,
  VARIANCE,
  MVS,
};

class ESPWiFiSensing : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void set_gain_compensation_enabled(bool enabled);
  void set_algorithm(CsiAlgorithm algorithm) { this->selected_algorithm_ = algorithm; }
  void set_motion_binary_sensor(binary_sensor::BinarySensor *sensor) { this->motion_binary_sensor_ = sensor; }
  void set_motion_threshold(float threshold) { this->motion_threshold_ = threshold; this->mvs_algorithm_.set_threshold(threshold); this->mvs_3_algorithm_.set_threshold(threshold); this->mvs_2_observer_.set_threshold(threshold); }
  void set_filter_window(uint32_t count) { this->mvs_algorithm_.set_filter_window(count); this->mvs_3_algorithm_.set_filter_window(count); this->mvs_2_observer_.set_filter_window(count); }
  void set_filter_count(uint32_t count) { this->mvs_algorithm_.set_filter_count(static_cast<uint8_t>(count)); this->mvs_3_algorithm_.set_filter_count(static_cast<uint8_t>(count)); this->mvs_2_observer_.set_filter_count(static_cast<uint8_t>(count)); }
  void set_update_interval(uint32_t ms) { this->mvs_algorithm_.set_update_interval(ms); this->mvs_3_algorithm_.set_update_interval(ms); this->mvs_2_observer_.set_update_interval(ms); }
  void set_quiet_boot_samples(uint32_t count) { this->mvs_algorithm_.set_quiet_boot_samples(count); this->mvs_3_algorithm_.set_quiet_boot_samples(count); this->mvs_2_observer_.set_quiet_boot_samples(count); }
  void set_quiet_alpha(float alpha) { this->mvs_algorithm_.set_quiet_alpha(alpha); this->mvs_3_algorithm_.set_quiet_alpha(alpha); this->mvs_2_observer_.set_quiet_alpha(alpha); }
  void set_quiet_update_limit(float limit) { this->mvs_algorithm_.set_quiet_update_limit(limit); this->mvs_3_algorithm_.set_quiet_update_limit(limit); this->mvs_2_observer_.set_quiet_update_limit(limit); }
  void set_ping_interval(uint32_t ms) { this->ping_interval_ms_ = ms; }
  void set_ping_enabled(bool enabled) {
    // One atomic word: parity is ON/OFF, upper bits identify transitions.
    uint32_t previous = this->ping_state_.load();
    while (((previous & 1U) != 0U) != enabled &&
           !this->ping_state_.compare_exchange_weak(previous, previous + 1U)) {}
  }
  void set_motion_debounce(uint32_t debounce) { this->motion_debounce_ = debounce; }
  void set_adaptive_threshold_enabled(bool enabled) { this->adaptive_threshold_enabled_ = enabled; }
  void set_sigma_multiplier(float multiplier) { this->adaptive_baseline_.set_sigma_multiplier(multiplier); this->sigma_multiplier_ = multiplier; }
  void set_baseline_rise_time(uint32_t time_ms) { this->adaptive_baseline_.set_baseline_rise_time(time_ms); this->baseline_rise_time_ms_ = time_ms; }
  void set_baseline_fall_time(uint32_t time_ms) { this->adaptive_baseline_.set_baseline_fall_time(time_ms); this->baseline_fall_time_ms_ = time_ms; }
  void set_learning_delay(uint32_t delay_ms) { this->adaptive_baseline_.set_learning_delay(delay_ms); this->learning_delay_ms_ = delay_ms; }
  void set_warmup_time(uint32_t time_ms) { this->warmup_time_ms_ = time_ms; }
  void set_motion_hold_time(uint32_t time_ms) { this->motion_hold_time_ms_ = time_ms < MvsAlgorithm::kMinimumHoldMs ? MvsAlgorithm::kMinimumHoldMs : time_ms; this->mvs_algorithm_.set_hold_time(this->motion_hold_time_ms_); this->mvs_3_algorithm_.set_hold_time(this->motion_hold_time_ms_); this->mvs_2_observer_.set_hold_time(this->motion_hold_time_ms_); }
  void set_statistics_window(uint32_t time_ms) { this->statistics_window_ms_ = time_ms; }
  void set_statistics_update(uint32_t time_ms) { this->statistics_update_ms_ = time_ms; }

  void set_motion_3_binary_sensor(binary_sensor::BinarySensor *sensor) { motion_3_binary_sensor_ = sensor; }
  void set_motion_mvs2_binary_sensor(binary_sensor::BinarySensor *sensor) { motion_mvs2_binary_sensor_ = sensor; }
  std::string mvs2_study_status() const;
  StudyDelivery &study_delivery() { return study_delivery_; }
  void set_motion_mvs3_binary_sensor(binary_sensor::BinarySensor *sensor) { motion_mvs3_binary_sensor_ = sensor; }
  void set_mvs3_motion_source(bool enabled) { mvs3_motion_source_.store(enabled, std::memory_order_relaxed); }
  void set_top3_binary_sensor(binary_sensor::BinarySensor *sensor) { top3_binary_sensor_ = sensor; }
  void set_ultima_minutos_sensor(sensor::Sensor *sensor) { ultima_minutos_sensor_ = sensor; }
  void set_portadora_mais_fraca_sensor(sensor::Sensor *sensor) { portadora_mais_fraca_sensor_ = sensor; }
  void set_via_text_sensor(text_sensor::TextSensor *sensor) { via_text_sensor_ = sensor; }
  void set_portadoras_top_text_sensor(text_sensor::TextSensor *sensor) { portadoras_top_text_sensor_ = sensor; }
  void set_top_classificacao_text_sensor(text_sensor::TextSensor *sensor) { top_classificacao_text_sensor_ = sensor; }
  std::string study_report() const { return study_data_.report(); }
  bool study_has_snapshot() const { return study_last_version_ != 0; }
  uint32_t study_snapshot_age_seconds() const;
  bool study_has_review() const { return study_data_.review != 0; }
  uint32_t study_review_age_seconds() const;

 protected:
  static void csi_callback_(
      void *ctx,
      wifi_csi_info_t *data
  );

  bool start_csi_();
  bool start_ping_();
  bool warmup_active_(uint32_t now) const;
  bool apply_motion_hold_(bool motion_detected, uint32_t now);
  void add_variation_sample_(uint32_t variation, uint32_t now);
  void prune_variation_samples_(uint32_t now);
  void publish_mvs3_ha_diagnostics_(uint32_t now);
  void publish_study_();

  // CSI
  volatile uint32_t csi_packet_count_{0};
  std::atomic<uint32_t> csi_128_packet_count_{0};
  std::atomic<uint32_t> csi_256_packet_count_{0};
  uint32_t csi_length_last_log_ms_{0};

  // Métrica calculada a partir do buffer CSI.
  volatile uint32_t latest_csi_metric_{0};
  volatile uint16_t latest_csi_len_{0};
  volatile bool new_csi_sample_{false};

  // Comparação entre amostras.
  uint32_t previous_csi_metric_{0};
  bool have_previous_sample_{false};

  // Estatísticas para o relatório.
  struct VariationSample {
    uint32_t value{0};
    uint32_t timestamp{0};
  };

  std::vector<VariationSample> variation_window_{};
  uint32_t variation_window_next_{0};
  uint32_t variation_window_count_{0};
  uint32_t variation_sum_{0};
  uint32_t variation_max_{0};
  bool variation_max_dirty_{false};
  uint32_t statistics_window_ms_{5000};
  uint32_t statistics_update_ms_{1000};

  uint32_t last_reported_count_{0};
  uint32_t last_report_time_{0};

  bool csi_started_{false};
  bool ping_started_{false};
  std::atomic<uint32_t> ping_state_{1};
  bool gain_compensation_enabled_{false};
  CsiAlgorithm selected_algorithm_{CsiAlgorithm::ABSOLUTE_SUM};

  binary_sensor::BinarySensor *motion_binary_sensor_{nullptr};

  bool adaptive_threshold_enabled_{true};
  float sigma_multiplier_{4.0f};
  uint32_t baseline_rise_time_ms_{1800000};
  uint32_t baseline_fall_time_ms_{1800000};
  uint32_t learning_delay_ms_{60000};
  uint32_t warmup_time_ms_{0};
  bool warmup_complete_logged_{false};
  AdaptiveBaseline adaptive_baseline_{};
  float motion_threshold_{9.5f};
  uint32_t motion_debounce_{2};
  uint32_t consecutive_above_threshold_{0};
  bool motion_state_{false};
  uint32_t motion_hold_time_ms_{0};
  uint32_t last_motion_time_{0};

  // Cross-task MVS confirmation snapshot; updated by Wi-Fi CSI callback.
  std::atomic<uint32_t> mvs_last_confirmation_ms_{0};
  std::atomic<bool> mvs_confirmation_seen_{false};
  bool mvs_published_state_{false};
  bool mvs_initial_state_published_{false};
  uint32_t mvs_last_logged_confirmation_ms_{0};
  std::atomic<uint32_t> mvs_last_packet_ms_{0};
  std::atomic<uint32_t> mvs_last_accepted_ms_{0};
  std::atomic<uint32_t> mvs_rejected_packets_{0};
  uint32_t mvs_diagnostic_started_ms_{0};
  std::atomic<uint32_t> mvs_last_observation_ms_{0};
  uint32_t mvs_last_stall_log_ms_{0};
  uint32_t ping_interval_ms_{100};
  esp_ping_handle_t ping_handle_{nullptr};

  binary_sensor::BinarySensor *motion_3_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *motion_mvs3_binary_sensor_{nullptr};
  std::atomic<bool> mvs3_motion_source_{true};
  bool mvs_selected_published_{false};
  bool mvs_selected_initial_published_{false};
  // Optional native ESPHome entities. No additional polling or MQTT needed.
  binary_sensor::BinarySensor *top3_binary_sensor_{nullptr};
  sensor::Sensor *ultima_minutos_sensor_{nullptr};
  sensor::Sensor *portadora_mais_fraca_sensor_{nullptr};
  text_sensor::TextSensor *via_text_sensor_{nullptr};
  text_sensor::TextSensor *portadoras_top_text_sensor_{nullptr};
  text_sensor::TextSensor *top_classificacao_text_sensor_{nullptr};
  bool mvs3_ha_last_silence_ready_{false};
  uint32_t mvs3_ha_last_silence_count_{UINT32_MAX};
  uint32_t mvs3_ha_last_silence_bins_[3]{UINT32_MAX, UINT32_MAX, UINT32_MAX};
  bool mvs3_ha_initialized_{false};
  uint32_t mvs3_ha_last_periodic_ms_{0};
  uint32_t mvs3_ha_last_confirmation_ms_{0};
  uint32_t mvs3_ha_last_route_{UINT32_MAX};
  uint32_t mvs3_ha_last_count_{UINT32_MAX};
  uint32_t mvs3_ha_last_bins_[3]{UINT32_MAX, UINT32_MAX, UINT32_MAX};
  uint32_t mvs3_ha_last_weakest_{UINT32_MAX};
  uint32_t mvs3_ha_last_age_minutes_{UINT32_MAX};
  bool mvs3_ha_last_seen_{false};
  bool mvs3_ha_last_weakest_valid_{false};

  // Isolated optional MVS2: never used by existing detector/learning/ping paths.
  binary_sensor::BinarySensor *motion_mvs2_binary_sensor_{nullptr};
  Mvs2Observer mvs_2_observer_{};
  std::atomic<uint32_t> mvs_2_last_confirmation_ms_{0};
  std::atomic<bool> mvs_2_confirmation_seen_{false};
  std::atomic<uint32_t> mvs_2_selection_{0};
  bool mvs_2_published_state_{false}, mvs_2_initial_state_published_{false};
  CsiParser csi_3_parser_{};
  ExperimentalMvsAlgorithm mvs_3_algorithm_{};
  std::atomic<uint32_t> mvs_3_last_confirmation_ms_{0};
  std::atomic<bool> mvs_3_confirmation_seen_{false};
  // Diagnostic-only: 0=none, 1=global48 fallback, 2=global70/30.
  std::atomic<uint32_t> mvs_3_last_confirmation_route_{0};
  bool mvs_3_published_state_{false};
  bool mvs_3_initial_state_published_{false};
  std::atomic<uint32_t> learn_low_{0}, learn_observations_{0};
  std::atomic<uint32_t> priority_count_{0}, priority_third_bin_{0};
  std::atomic<uint32_t> priority_bins_[2]{};
  // Experimental data never feed the operational TOP or detector.
  StudyDelivery study_delivery_{};
  CsiStudySnapshot study_snapshot_{};
  uint32_t study_source_eligible_{0}, study_source_blocks_{0}, study_source_revisions_{0};
  uint32_t study_source_review_{0}, study_source_review_seconds_{0};
  bool study_source_seen_{false};
  CsiStudyData study_data_{};
  uint32_t study_last_version_{0}, study_last_logged_review_{0};
  EspIdfCsiDriver driver_{};
  CsiPipeline pipeline_{};
  AbsoluteSumAlgorithm absolute_sum_algorithm_{};
  VarianceAlgorithm variance_algorithm_{};
  MvsAlgorithm mvs_algorithm_{};
};

}  // namespace esp_wifi_sensing
}  // namespace esphome
