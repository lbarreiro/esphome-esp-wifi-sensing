#include "wifi_sensing.h"
#include "csi_timestamp.h"

#include <cstdlib>
#include <cstdio>
#include <limits>

#include "esp_err.h"
#include "esp_netif.h"
#include "esp_timer.h"

namespace esphome {
/**
 * @file ESPWiFiSensing Component Architecture Documentation
 * 
 * COMPONENT LIFECYCLE:
 * ====================
 * 1. setup() - Initialization phase
 *    - Called once at component startup
 *    - Logs that CSI variation test is starting
 *    - Does NOT initialize CSI or ping yet (deferred to loop)
 * 
 * 2. loop() - Main execution loop (called repeatedly)
 *    - Phase 1: Lazy initialization of CSI receiver
 *      * Calls start_csi_() on first iteration
 *      * Registers csi_callback_ with ESP-IDF wifi stack
 *      * Retries every 1000ms if initialization fails
 *    - Phase 2: Lazy initialization of ping service
 *      * Calls start_ping_() after CSI is ready
 *      * Configures ping to gateway at 10 pings/second (100ms interval)
 *      * Retries every 1000ms if initialization fails
 *    - Phase 3: Process incoming CSI samples
 *      * Calculates variation metrics between consecutive samples
 *      * Maintains rolling statistics (sum, max, count)
 *    - Phase 4: Report statistics window
 *      * Publishes aggregated metrics at the configured update interval
 *      * Keeps the configured history in a sliding window
 * 
 * CSI ACQUISITION FLOW:
 * ====================
 * Entry Point: start_csi_()
 *   1. Query AP info via esp_wifi_sta_get_ap_info() to confirm Wi-Fi connection
 *   2. Register callback via esp_wifi_set_csi_rx_cb(ESPWiFiSensing::csi_callback_, this)
 *      - Uses static method with context pointer for callback dispatch
 *   3. Configure CSI via esp_wifi_set_csi_config() with default config
 *   4. Enable CSI via esp_wifi_set_csi(true)
 *   5. Once enabled, csi_callback_() invoked asynchronously per packet received
 * 
 * Callback Processing: csi_callback_()
 *   - Static callback from ESP-IDF driver layer
 *   - Extracts CSI buffer (wifi_csi_info_t.buf) containing I/Q subcarrier data
 *   - Computes simple metric: sum of absolute values of all CSI bytes
 *   - Sets new_csi_sample_ flag for loop() to process in next iteration
 *   - Thread-safe: callback updates only volatile member variables
 * 
 * ESPHOME API USAGE:
 * ==================
 * - ESPHome component base class pattern (setup/loop/dump_config lifecycle)
 * - No direct ESPHome sensor/API bindings visible (output mechanism not in this file)
 * - Logging framework: ESP_LOGI, ESP_LOGW, ESP_LOGE, ESP_LOGCONFIG macros
 * - Configuration dump: dump_config() for component introspection
 * - Likely inherits from esphome::Component base class (inferred)
 * - Assumes ESPHome integration layer handles WiFi initialization before setup()
 * 
 * ESPRESSIF OFFICIAL CSI LIBRARY COMPATIBILITY:
 * ==============================================
 * Current implementation uses:
 *   - Low-level ESP-IDF APIs: esp_wifi_set_csi_rx_cb(), esp_wifi_set_csi()
 *   - Direct CSI buffer access: reinterpret_cast<int8_t*>(data->buf)
 *   - Raw metrics on unprocessed CSI subcarrier values
 * 
 * Official esp-radar library (Espressif's CSI sensing stack) could replace:
 *   - BUT requires file dependency analysis to determine if esp-radar is:
 *     * Already integrated into this project
 *     * Compatible with ESPHome's build system
 *     * Provides necessary WiFi presence detection without extra overhead
 *   - esp-radar would handle subcarrier processing, FMCW algorithms
 *   - Current approach (step 5) appears to be experimental baseline
 *   - Architecture suggests this is prototype; production may integrate esp-radar
 * 
 * TECHNICAL RISKS:
 * ================
 * RISK 1: Callback Threading
 *   - csi_callback_() invoked from WiFi driver ISR/task context (not loop context)
 *   - Current code uses only atomic member assignments (latest_csi_metric_, flag)
 *   - Risk: If loop() reads 64-bit metrics, potential tearing on 32-bit CPU
 *   - Mitigation needed: Verify all member updates are atomic or guarded by mutex
 * 
 * RISK 2: Blocking Operations in Loop
 *   - delay(1000) in loop during initialization blocks entire component
 *   - Prevents ESPHome from servicing other components during startup
 *   - Should use non-blocking timer mechanism (e.g., last_attempt_time_)
 *   - Impact: Startup delay multiplies if CSI or ping init fails
 * 
 * RISK 3: Metric Simplicity for Production
 *   - Sum-of-absolute-CSI metric is NOT presence detection algorithm
 *   - No filtering, no ML model, no multipath rejection
 *   - High susceptibility to environmental noise and static objects
 *   - Risk: False positives in presence detection cannot be avoided with current metric
 *   - Code comments acknowledge this is "Step 5" (experimental baseline only)
 * 
 * RISK 4: Memory and Buffer Management
 *   - CSI buffer lifetime: callback receives pointer to ESP-IDF managed buffer
 *   - Current code reads buffer but does NOT copy; relies on synchronous processing
 *   - Risk: If metric calculation is slow or delayed, buffer may be reused/freed
 *   - Mitigation: Verify buffer is valid for entire callback duration (likely true)
 * 
 * RISK 5: Ping-CSI Coupling Assumption
 *   - Code assumes ping traffic triggers CSI reception
 *   - No confirmation that ping packets actually cause CSI capture
 *   - Risk: WiFi driver may not generate CSI for outbound ping frames
 *   - Mitigation needed: Verify CSI is captured for both RX and TX directions
 * 
 * RISK 6: Missing Error Recovery
 *   - Once CSI/ping started, no mechanism to detect failure and restart
 *   - If WiFi driver crashes or callback stops, loop() continues but produces stale data
 *   - Missing watchdog on packet_count or variation metrics
 *   - Risk: Silent data corruption (reports last valid metric indefinitely)
 * 
 * REQUIRED FILES FOR COMPLETE ANALYSIS:
 * =====================================
 * Please provide:
 *   1. wifi_sensing.h - Member variable declarations, class definition
 *   2. CMakeLists.txt or manifest.yaml - Build configuration and dependencies
 *   3. Any caller/wrapper code showing how metrics are exported to ESPHome
 *   4. Header file to confirm thread-safety guarantees on member variables
 */
namespace esp_wifi_sensing {

static const char *const TAG = "esp_wifi_sensing";

// Recover CSI only after a prolonged outage; retry at most every five minutes.
static constexpr uint32_t kMvsCsiStallTimeoutMs = 5U * 60U * 1000U;


void ESPWiFiSensing::set_gain_compensation_enabled(bool enabled) {
  this->gain_compensation_enabled_ = enabled;
  this->pipeline_.set_gain_compensation_enabled(enabled);
}


void ESPWiFiSensing::setup() {
  ESP_LOGI(TAG, "ESP Wi-Fi Sensing bridge starting...");
  ESP_LOGI(TAG, "CSI sensing initialization");
  this->pipeline_.set_gain_compensation_enabled(this->gain_compensation_enabled_);
}


// Publish compact native ESPHome diagnostics using callback-owned atomic
// snapshots. No CSI parsing, logging or networking occurs in the Wi-Fi task.
// Selected carriers and route publish on change; age refreshes once a minute.
void ESPWiFiSensing::publish_mvs3_ha_diagnostics_(uint32_t now) {
  if (top3_binary_sensor_ == nullptr && ultima_minutos_sensor_ == nullptr &&
      portadora_mais_fraca_sensor_ == nullptr && via_text_sensor_ == nullptr &&
      portadoras_top_text_sensor_ == nullptr && top_classificacao_text_sensor_ == nullptr)
    return;

  const bool seen = mvs_3_confirmation_seen_.load(std::memory_order_acquire);
  const uint32_t confirmed_at = mvs_3_last_confirmation_ms_.load(std::memory_order_relaxed);
  const uint32_t route = mvs_3_last_confirmation_route_.load(std::memory_order_relaxed);
  const uint32_t count = priority_count_.load(std::memory_order_acquire);
  const uint32_t bins[3] = {
    priority_bins_[0].load(std::memory_order_relaxed),
    priority_bins_[1].load(std::memory_order_relaxed),
    priority_third_bin_.load(std::memory_order_relaxed)
  };
  const bool weakest_valid = learn_observations_.load(std::memory_order_relaxed) > 0;
  const uint32_t weakest = learn_low_.load(std::memory_order_relaxed);
  const bool initial = !mvs3_ha_initialized_;
  const bool periodic = initial ||
      static_cast<uint32_t>(now - mvs3_ha_last_periodic_ms_) >= 60000U;
  const bool selection_changed = initial || count != mvs3_ha_last_count_ ||
      bins[0] != mvs3_ha_last_bins_[0] || bins[1] != mvs3_ha_last_bins_[1] ||
      bins[2] != mvs3_ha_last_bins_[2];
  const bool confirmation_changed = initial || seen != mvs3_ha_last_seen_ ||
      (seen && confirmed_at != mvs3_ha_last_confirmation_ms_);
  const bool route_changed = initial || route != mvs3_ha_last_route_;
  const bool weakest_changed = initial || weakest != mvs3_ha_last_weakest_ ||
      weakest_valid != mvs3_ha_last_weakest_valid_;
  if (!periodic && !selection_changed && !confirmation_changed &&
      !route_changed && !weakest_changed) return;

  if (selection_changed) {
    if (top3_binary_sensor_ != nullptr)
      top3_binary_sensor_->publish_state(count >= 2);
    if (portadoras_top_text_sensor_ != nullptr) {
      char carrier_ids[16]{};
      if (count == 2) {
        std::snprintf(carrier_ids, sizeof(carrier_ids), "%u,%u",
                      static_cast<unsigned>(bins[0]), static_cast<unsigned>(bins[1]));
      } else if (count >= 3) {
        std::snprintf(carrier_ids, sizeof(carrier_ids), "%u,%u,%u",
                      static_cast<unsigned>(bins[0]), static_cast<unsigned>(bins[1]),
                      static_cast<unsigned>(bins[2]));
      }
      // Empty text means no qualified group, never a misleading "0" carrier.
      portadoras_top_text_sensor_->publish_state(carrier_ids);
    }
  }

  if (via_text_sensor_ != nullptr && route_changed) {
    const char *via = route == 2 ? "GLOBAL70" : route == 1 ? "GLOBAL48" : "SEM";
    via_text_sensor_->publish_state(via);
  }

  if (ultima_minutos_sensor_ != nullptr && (periodic || confirmation_changed)) {
    if (seen) {
      // Integer minutes, so HA sees 0, 1, 2... without extra sub-minute traffic.
      const uint32_t age_min = csi_elapsed_or_zero(now, confirmed_at) / 60000U;
      if (initial || !mvs3_ha_last_seen_ || age_min != mvs3_ha_last_age_minutes_)
        ultima_minutos_sensor_->publish_state(static_cast<float>(age_min));
      mvs3_ha_last_age_minutes_ = age_min;
    } else if (initial || mvs3_ha_last_seen_) {
      // Unknown until the first real motion confirmation (also after reboot).
      ultima_minutos_sensor_->publish_state(std::numeric_limits<float>::quiet_NaN());
    }
  }

  if (portadora_mais_fraca_sensor_ != nullptr && weakest_changed) {
    portadora_mais_fraca_sensor_->publish_state(
        weakest_valid ? static_cast<float>(weakest) : std::numeric_limits<float>::quiet_NaN());
  }

  if (periodic) mvs3_ha_last_periodic_ms_ = now;
  mvs3_ha_last_confirmation_ms_ = confirmed_at;
  mvs3_ha_last_seen_ = seen;
  mvs3_ha_last_route_ = route;
  mvs3_ha_last_count_ = count;
  for (size_t i = 0; i < 3; ++i) mvs3_ha_last_bins_[i] = bins[i];
  mvs3_ha_last_weakest_ = weakest;
  mvs3_ha_last_weakest_valid_ = weakest_valid;
  mvs3_ha_initialized_ = true;
}


std::string ESPWiFiSensing::mvs2_study_status() const {
  const uint32_t packed = mvs_2_selection_.load(std::memory_order_acquire);
  std::string status = "MVS2 TOP OBSERVADOR: ";
  const uint32_t count = packed & 3U;
  if (!count) status += "INATIVO";
  for (uint32_t i = 0; i < count; ++i) {
    if (i) status += ", ";
    status += std::to_string((packed >> (3U + 6U*i)) & 63U);
  }
  status += (packed & 4U) ? " (QUALIDADE)" : " (MOVIMENTO; estudo pendente)";
  return status;
}

uint32_t ESPWiFiSensing::study_snapshot_age_seconds() const {
  return static_cast<uint32_t>(esp_timer_get_time() / 1000000LL) - study_data_.at_seconds;
}
uint32_t ESPWiFiSensing::study_review_age_seconds() const {
  return static_cast<uint32_t>(esp_timer_get_time() / 1000000LL) - study_data_.review_seconds;
}

void ESPWiFiSensing::publish_study_() {
  if (!study_snapshot_.read(study_data_, study_last_version_) &&
      (top_classificacao_text_sensor_ == nullptr || mvs3_ha_last_silence_count_ != UINT32_MAX)) return;
  const bool ready = study_data_.ready;
  uint32_t bins[3]{};
  const uint32_t count = study_data_.experimental_top(bins);
  if (top_classificacao_text_sensor_ != nullptr &&
      study_publication_changed(mvs3_ha_last_silence_ready_,
          mvs3_ha_last_silence_count_, mvs3_ha_last_silence_bins_, ready, count, bins)) {
    top_classificacao_text_sensor_->publish_state(study_data_.classification());
    mvs3_ha_last_silence_ready_ = ready;
    mvs3_ha_last_silence_count_ = count;
    for (size_t i = 0; i < 3; ++i) mvs3_ha_last_silence_bins_[i] = bins[i];
  }
  if (study_last_logged_review_ != study_data_.review) {
    study_last_logged_review_ = study_data_.review;
    // ESPHome log lines are bounded; emit each row separately.
    const std::string report = study_data_.report();
    size_t start = 0;
    while (start < report.size()) {
      size_t end = report.find('\n', start);
      if (end == std::string::npos) end = report.size();
      ESP_LOGI(TAG, "%.*s", static_cast<int>(end - start), report.c_str() + start);
      start = end + 1;
    }
  }
}

void ESPWiFiSensing::loop() {
  if (!this->csi_started_) {
    if (!this->start_csi_()) {
      delay(1000);
      return;
    }

    this->csi_started_ = true;
    ESP_LOGI(TAG, "CSI enabled");
  }

  if ((this->ping_state_.load() & 1U) == 0U) {
    if (this->ping_started_ && this->ping_handle_ != nullptr) {
      const esp_err_t stop_err = esp_ping_stop(this->ping_handle_);
      if (stop_err != ESP_OK) {
        ESP_LOGE(TAG, "Could not stop router ping: %s", esp_err_to_name(stop_err));
      } else {
        const esp_err_t delete_err = esp_ping_delete_session(this->ping_handle_);
        if (delete_err != ESP_OK) {
          ESP_LOGE(TAG, "Could not delete router ping session: %s", esp_err_to_name(delete_err));
        } else {
          this->ping_handle_ = nullptr;
          this->ping_started_ = false;
          ESP_LOGI(TAG, "Router ping stopped by Home Assistant");
        }
      }
    }
  } else if (!this->ping_started_) {
    if (!this->start_ping_()) {
      delay(1000);
      return;
    }

    this->ping_started_ = true;
    ESP_LOGI(TAG, "Router ping started (interval=%u ms)",
             static_cast<unsigned>(this->ping_interval_ms_));
  }

  const uint32_t now = millis();

  if (this->selected_algorithm_ == CsiAlgorithm::MVS) {
    publish_study_();
    if (motion_3_binary_sensor_ != nullptr) {
      const bool seen_3 = mvs_3_confirmation_seen_.load(std::memory_order_acquire);
      const uint32_t last_3 = mvs_3_last_confirmation_ms_.load(std::memory_order_relaxed);
      const bool active_3 = seen_3 && static_cast<uint32_t>(now - last_3) < motion_hold_time_ms_;
      if (motion_mvs3_binary_sensor_ != nullptr && !mvs_3_initial_state_published_) {
        motion_mvs3_binary_sensor_->publish_state(false);mvs_3_initial_state_published_=true;
      }
      if(active_3!=mvs_3_published_state_){
        mvs_3_published_state_=active_3;
        if(motion_mvs3_binary_sensor_)motion_mvs3_binary_sensor_->publish_state(active_3);
      }
      publish_mvs3_ha_diagnostics_(now);
    }
    // Hold expiry must run on every ESPHome loop, including when CSI stops.
    const bool seen = this->mvs_confirmation_seen_.load(std::memory_order_acquire);
    const uint32_t last = this->mvs_last_confirmation_ms_.load(std::memory_order_relaxed);
    const bool active = seen && static_cast<uint32_t>(now - last) < this->motion_hold_time_ms_;
    if(!this->mvs_initial_state_published_&&this->motion_3_binary_sensor_){
      this->motion_3_binary_sensor_->publish_state(false);this->mvs_initial_state_published_=true;
    }
    if(active!=this->mvs_published_state_){
      this->mvs_published_state_=active;
      ESP_LOGI(TAG,"MVS1 observer %s (hold=%u ms)",active?"ON":"OFF",static_cast<unsigned>(this->motion_hold_time_ms_));
      if(this->motion_3_binary_sensor_)this->motion_3_binary_sensor_->publish_state(active);
    }
    const bool seen_3_now=this->mvs_3_confirmation_seen_.load(std::memory_order_acquire);
    const uint32_t last_3_now=this->mvs_3_last_confirmation_ms_.load(std::memory_order_relaxed);
    const bool selected_mvs3_active=seen_3_now&&static_cast<uint32_t>(now-last_3_now)<this->motion_hold_time_ms_;
    const bool selected=this->mvs3_motion_source_.load(std::memory_order_relaxed)?selected_mvs3_active:active;
    if(!this->mvs_selected_initial_published_&&this->motion_binary_sensor_){
      this->motion_binary_sensor_->publish_state(false);this->mvs_selected_initial_published_=true;
    }
    if(selected!=this->mvs_selected_published_){
      this->mvs_selected_published_=selected;
      if(this->motion_binary_sensor_)this->motion_binary_sensor_->publish_state(selected);
    }
    const uint32_t last_packet = this->mvs_last_packet_ms_.load(std::memory_order_relaxed);
    const uint32_t last_accepted = this->mvs_last_accepted_ms_.load(std::memory_order_relaxed);
    const uint32_t last_observation = this->mvs_last_observation_ms_.load(std::memory_order_relaxed);
    if (this->mvs_diagnostic_started_ms_ == 0) this->mvs_diagnostic_started_ms_ = now;
    // The CSI callback may record a timestamp just after this loop's 'now'.
    // Clamp that cross-task skew instead of reporting ~2^32 ms of CSI loss.
    const uint32_t packet_age = csi_elapsed_or_zero(now, last_packet ? last_packet : this->mvs_diagnostic_started_ms_);
    const uint32_t accepted_age = csi_elapsed_or_zero(now, last_accepted ? last_accepted : this->mvs_diagnostic_started_ms_);
    const uint32_t observation_age = csi_elapsed_or_zero(now, last_observation ? last_observation : this->mvs_diagnostic_started_ms_);
    if (observation_age >= kMvsCsiStallTimeoutMs &&
        static_cast<uint32_t>(now - this->mvs_last_stall_log_ms_) >= kMvsCsiStallTimeoutMs) {
      if (packet_age >= kMvsCsiStallTimeoutMs) {
        ESP_LOGW(TAG, "MVS CSI stalled: no CSI packets for %u ms; attempting receiver recovery",
                 static_cast<unsigned>(packet_age));
        if (this->driver_.restart(this, ESPWiFiSensing::csi_callback_)) {
          ESP_LOGI(TAG, "MVS CSI receiver restarted after prolonged packet stall");
        } else {
          ESP_LOGW(TAG, "MVS CSI receiver restart failed; will retry in five minutes");
        }
      } else if (accepted_age >= kMvsCsiStallTimeoutMs) {
        ESP_LOGW(TAG, "MVS CSI stalled: packets received but unsupported/rejected for %u ms (rejected=%u)",
                 static_cast<unsigned>(accepted_age), static_cast<unsigned>(this->mvs_rejected_packets_.load(std::memory_order_relaxed)));
      } else {
        ESP_LOGW(TAG, "MVS CSI stalled: valid packets received but no observations for %u ms",
                 static_cast<unsigned>(observation_age));
      }
      this->mvs_last_stall_log_ms_ = now;
    }
    // MVS2 publishes independently, AFTER the existing MVS1/MVS3 paths.
    if (motion_mvs2_binary_sensor_ != nullptr) {
      const bool seen_2 = mvs_2_confirmation_seen_.load(std::memory_order_acquire);
      const uint32_t last_2 = mvs_2_last_confirmation_ms_.load(std::memory_order_relaxed);
      const bool active_2 = seen_2 && static_cast<uint32_t>(now - last_2) < motion_hold_time_ms_;
      if (!mvs_2_initial_state_published_) {
        motion_mvs2_binary_sensor_->publish_state(false);
        mvs_2_initial_state_published_ = true;
      }
      if (active_2 != mvs_2_published_state_) {
        mvs_2_published_state_ = active_2;
        motion_mvs2_binary_sensor_->publish_state(active_2);
      }
    }
    this->new_csi_sample_ = false;
    return;
  }

  if (this->new_csi_sample_) {
    const uint32_t metric = this->latest_csi_metric_;

    this->new_csi_sample_ = false;

    if (this->have_previous_sample_) {
      uint32_t variation;

      if (metric >= this->previous_csi_metric_) {
        variation = metric - this->previous_csi_metric_;
      } else {
        variation = this->previous_csi_metric_ - metric;
      }

      this->add_variation_sample_(variation, millis());
    }

    this->previous_csi_metric_ = metric;
    this->have_previous_sample_ = true;
  }

  if (now - this->last_report_time_ < this->statistics_update_ms_) {
    return;
  }

  this->last_report_time_ = now;
  const uint32_t current = this->csi_packet_count_;
  const uint32_t received = current - this->last_reported_count_;
  this->last_reported_count_ = current;

  uint32_t average_variation = 0;
  this->prune_variation_samples_(now);
  if (this->variation_window_count_ > 0) {
    average_variation = this->variation_sum_ / this->variation_window_count_;
  }

  ESP_LOGI(TAG, "CSI: packets=%u/%us len=%u metric=%u variation avg=%u max=%u samples=%u",
           static_cast<unsigned>(received), static_cast<unsigned>(this->statistics_update_ms_ / 1000),
           static_cast<unsigned>(this->latest_csi_len_), static_cast<unsigned>(this->latest_csi_metric_),
           static_cast<unsigned>(average_variation), static_cast<unsigned>(this->variation_max_),
           static_cast<unsigned>(this->variation_window_count_));


  if (this->warmup_active_(now)) {
    this->consecutive_above_threshold_ = 0;
    this->motion_state_ = false;
    if (this->motion_binary_sensor_ != nullptr) this->motion_binary_sensor_->publish_state(false);
    return;
  }

  if (this->adaptive_threshold_enabled_ && !this->adaptive_baseline_.initialized()) {
    this->adaptive_baseline_.update(static_cast<float>(average_variation), false, now, this->statistics_update_ms_);
  }

  const float decision_threshold = this->adaptive_threshold_enabled_ ? this->adaptive_baseline_.adaptive_threshold() : this->motion_threshold_;
  bool motion_detected = false;
  if (static_cast<float>(average_variation) > decision_threshold) {
    this->consecutive_above_threshold_++;
    motion_detected = this->consecutive_above_threshold_ >= this->motion_debounce_;
  } else {
    this->consecutive_above_threshold_ = 0;
  }

  if (this->adaptive_threshold_enabled_) {
    this->adaptive_baseline_.update(static_cast<float>(average_variation), motion_detected, now, this->statistics_update_ms_);
  }

  this->motion_state_ = this->apply_motion_hold_(motion_detected, now);
  if (this->motion_binary_sensor_ != nullptr) this->motion_binary_sensor_->publish_state(this->motion_state_);
}


void ESPWiFiSensing::add_variation_sample_(uint32_t variation, uint32_t now) {
  if (this->variation_window_.empty()) {
    const uint32_t expected_samples = (this->statistics_window_ms_ / 100) + 2;
    const uint32_t capacity = expected_samples < 8 ? 8 : expected_samples;
    this->variation_window_.resize(capacity);
  }

  if (this->variation_window_count_ == this->variation_window_.size()) {
    const VariationSample &oldest =
        this->variation_window_[this->variation_window_next_];
    this->variation_sum_ -= oldest.value;
    if (oldest.value == this->variation_max_) {
      this->variation_max_dirty_ = true;
    }
  } else {
    this->variation_window_count_++;
  }

  this->variation_window_[this->variation_window_next_] =
      VariationSample{variation, now};
  this->variation_window_next_ =
      (this->variation_window_next_ + 1) % this->variation_window_.size();
  this->variation_sum_ += variation;

  if (!this->variation_max_dirty_ && variation > this->variation_max_) {
    this->variation_max_ = variation;
  }

  this->prune_variation_samples_(now);
}


void ESPWiFiSensing::prune_variation_samples_(uint32_t now) {
  if (this->variation_window_.empty()) {
    return;
  }

  while (this->variation_window_count_ > 0) {
    const uint32_t oldest_index =
        (this->variation_window_next_ + this->variation_window_.size() -
         this->variation_window_count_) % this->variation_window_.size();
    const VariationSample &oldest = this->variation_window_[oldest_index];

    if (now - oldest.timestamp <= this->statistics_window_ms_) {
      break;
    }

    this->variation_sum_ -= oldest.value;
    if (oldest.value == this->variation_max_) {
      this->variation_max_dirty_ = true;
    }
    this->variation_window_count_--;
  }

  if (this->variation_window_count_ == 0) {
    this->variation_sum_ = 0;
    this->variation_max_ = 0;
    this->variation_max_dirty_ = false;
    return;
  }

  if (this->variation_max_dirty_) {
    uint32_t max_value = 0;
    for (uint32_t i = 0; i < this->variation_window_count_; i++) {
      const uint32_t index =
          (this->variation_window_next_ + this->variation_window_.size() -
           this->variation_window_count_ + i) % this->variation_window_.size();
      if (this->variation_window_[index].value > max_value) {
        max_value = this->variation_window_[index].value;
      }
    }
    this->variation_max_ = max_value;
    this->variation_max_dirty_ = false;
  }
}


bool ESPWiFiSensing::warmup_active_(uint32_t now) const {
  return this->warmup_time_ms_ > 0 && now < this->warmup_time_ms_;
}


bool ESPWiFiSensing::apply_motion_hold_(bool motion_detected, uint32_t now) {
  if (motion_detected) {
    this->last_motion_time_ = now;
    return true;
  }

  if (this->motion_hold_time_ms_ == 0 || !this->motion_state_) {
    return false;
  }

  return now - this->last_motion_time_ < this->motion_hold_time_ms_;
}

bool ESPWiFiSensing::start_csi_() {
  wifi_ap_record_t ap_info{};

  esp_err_t err =
      esp_wifi_sta_get_ap_info(&ap_info);

  if (err != ESP_OK) {
    return false;
  }

  ESP_LOGI(
      TAG,
      "Wi-Fi ready - RSSI %d dBm, channel %u",
      ap_info.rssi,
      ap_info.primary
  );

  if (!this->driver_.start(this, ESPWiFiSensing::csi_callback_)) {
    return false;
  }

  return true;
}


bool ESPWiFiSensing::start_ping_() {
  esp_netif_t *netif =
      esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");

  if (netif == nullptr) {
    ESP_LOGW(TAG, "Wi-Fi STA netif not ready");
    return false;
  }

  esp_netif_ip_info_t ip_info{};

  esp_err_t err =
      esp_netif_get_ip_info(
          netif,
          &ip_info
      );

  if (err != ESP_OK) {
    ESP_LOGE(
        TAG,
        "esp_netif_get_ip_info failed: %s",
        esp_err_to_name(err)
    );

    return false;
  }

  if (ip_info.gw.addr == 0) {
    ESP_LOGW(TAG, "Gateway not available yet");
    return false;
  }

  ESP_LOGI(
      TAG,
      "Router gateway: " IPSTR,
      IP2STR(&ip_info.gw)
  );

  esp_ping_config_t ping_config =
      ESP_PING_DEFAULT_CONFIG();

  ip_addr_t target_addr{};
  #if LWIP_IPV6
  target_addr.type = IPADDR_TYPE_V4;
  #endif

  ip4_addr_set_u32(
      ip_2_ip4(&target_addr),
      ip_info.gw.addr
  );

  ping_config.target_addr = target_addr;

  ping_config.count = ESP_PING_COUNT_INFINITE;

  // Mantemos exatamente os 10 pings/s do Passo 4.
  ping_config.interval_ms = this->ping_interval_ms_;
  ping_config.timeout_ms = 80;
  ping_config.data_size = 32;

  esp_ping_callbacks_t callbacks{};

  err =
      esp_ping_new_session(
          &ping_config,
          &callbacks,
          &this->ping_handle_
      );

  if (err != ESP_OK) {
    ESP_LOGE(
        TAG,
        "esp_ping_new_session failed: %s",
        esp_err_to_name(err)
    );

    this->ping_handle_ = nullptr;
    return false;
  }

  err =
      esp_ping_start(
          this->ping_handle_
      );

  if (err != ESP_OK) {
    ESP_LOGE(
        TAG,
        "esp_ping_start failed: %s",
        esp_err_to_name(err)
    );

    esp_ping_delete_session(
        this->ping_handle_
    );

    this->ping_handle_ = nullptr;

    return false;
  }

  ESP_LOGI(TAG, "Router ping running: interval=%u ms", static_cast<unsigned>(this->ping_interval_ms_));

  return true;
}


void ESPWiFiSensing::csi_callback_(
    void *ctx,
    wifi_csi_info_t *data
) {
  if (
      ctx == nullptr ||
      data == nullptr ||
      data->buf == nullptr ||
      data->len == 0
  ) {
    return;
  }

  auto *self =
      static_cast<ESPWiFiSensing *>(ctx);

  self->csi_packet_count_++;
  if (data->len == 128) self->csi_128_packet_count_.fetch_add(1, std::memory_order_relaxed);
  if (data->len == 256) self->csi_256_packet_count_.fetch_add(1, std::memory_order_relaxed);
  if (self->selected_algorithm_ == CsiAlgorithm::MVS)
    self->mvs_last_packet_ms_.store(millis(), std::memory_order_relaxed);

  // -------------------------------------------------------
  // Métrica experimental para o teste.
  //
  // O algoritmo selecionado processa o pacote CSI após os
  // estágios comuns da pipeline.
  //
  // NÃO é ainda um algoritmo de presença.
  // Queremos apenas descobrir se a métrica reage fisicamente
  // quando alguém altera o caminho do sinal Wi-Fi.
  // -------------------------------------------------------

  const int8_t *buf =
      reinterpret_cast<const int8_t *>(data->buf);

  CsiPacket packet{};
  packet.len = data->len;
  packet.raw_bytes = buf;
  packet.rx_ctrl = &data->rx_ctrl;
  packet.first_word_invalid = data->first_word_invalid;

  self->pipeline_.process_packet(packet);

  const ParsedCsiPacket &parsed_packet = self->pipeline_.latest_parsed_packet();

  if (self->selected_algorithm_ == CsiAlgorithm::MVS) {
    const uint32_t sample_now = millis();
    if (parsed_packet.layout_supported && parsed_packet.count >= MvsAlgorithm::kBins)
      self->mvs_last_accepted_ms_.store(sample_now, std::memory_order_relaxed);
    else
      self->mvs_rejected_packets_.fetch_add(1, std::memory_order_relaxed);
    const MvsResult result = self->mvs_algorithm_.process(parsed_packet, sample_now,
        (self->ping_state_.load() & 1U) != 0U);
    if (result.observation_added) self->mvs_last_observation_ms_.store(sample_now, std::memory_order_relaxed);
    // Only actual confirmed detections refresh the hold, never stale CSI state.
    if (result.motion) {
      const uint32_t confirmed_at = self->mvs_algorithm_.last_motion_time();
      self->mvs_last_confirmation_ms_.store(confirmed_at, std::memory_order_relaxed);
      self->mvs_confirmation_seen_.store(true, std::memory_order_release);
    }
    self->motion_state_ = result.motion;
    self->latest_csi_metric_ = static_cast<uint32_t>(result.score * 100.0f);
    // MVS-3 parses ORIGINAL CSI bytes into its own parser and private state.
    // It never reads the MVS-256 decision, score, profile or learning state.
    if (packet.len == 256 && self->motion_binary_sensor_ != nullptr) {
      const auto &raw_256 = self->csi_3_parser_.parse(packet);
      const auto third = self->mvs_3_algorithm_.process(raw_256, sample_now);
      if (third.motion) {
        // Publish diagnostic route before announcing the confirmed timestamp.
        self->mvs_3_last_confirmation_route_.store(self->mvs_3_algorithm_.last_confirmation_route(),
                                                   std::memory_order_relaxed);
        self->mvs_3_last_confirmation_ms_.store(self->mvs_3_algorithm_.last_motion_time(), std::memory_order_relaxed);
        self->mvs_3_confirmation_seen_.store(true, std::memory_order_release);
      }
      const bool primary_held=self->mvs_confirmation_seen_.load(std::memory_order_acquire)&&
          static_cast<uint32_t>(sample_now-self->mvs_last_confirmation_ms_.load())<self->motion_hold_time_ms_;
      const bool learned_held=self->mvs_3_confirmation_seen_.load(std::memory_order_acquire)&&
          static_cast<uint32_t>(sample_now-self->mvs_3_last_confirmation_ms_.load())<self->motion_hold_time_ms_;
      const bool quiet_allowed=self->mvs_algorithm_.calibration_ready() &&
          self->mvs_3_algorithm_.calibration_ready() &&
          !result.motion&&!third.motion&&!primary_held&&!learned_held;
      const auto &learn=self->mvs_3_algorithm_.learning();
      auto &noise=self->mvs_3_algorithm_.noise_learning();
      // 256-byte path only. Include parser layout and the C6 PHY metadata
      // actually available in ESP-IDF 5.5.x (not legacy sig_mode/cwb).
      uint32_t format = static_cast<uint32_t>(raw_256.count) |
          (static_cast<uint32_t>(raw_256.first_word_invalid) << 9U);
#if CONFIG_IDF_TARGET_ESP32C6
      format |= (static_cast<uint32_t>(data->rx_ctrl.cur_bb_format) << 10U) |
                (static_cast<uint32_t>(data->rx_ctrl.second) << 14U) |
                (static_cast<uint32_t>(data->rx_ctrl.rx_channel_estimate_len) << 18U);
#endif
      const uint32_t ping_state = self->ping_state_.load();
      noise.observe_study_packet(raw_256, data->mac, data->rx_ctrl.channel, format, sample_now,
          (ping_state & 1U) != 0U, quiet_allowed, learn.in_episode(),
          learn.last_raw_motion(), learn.eligible_episodes(), ping_state);

      const uint32_t eligible = learn.eligible_episodes(), revisions = learn.revisions();
      const uint32_t blocks = noise.accepted_blocks();
      const uint32_t top_count = static_cast<uint32_t>(self->mvs_3_algorithm_.priority_count());
      uint32_t top[3]{};
      for (size_t i = 0; i < top_count; ++i)
        top[i] = static_cast<uint32_t>(self->mvs_3_algorithm_.priority_bin(i));
      const bool new_episode = eligible != self->study_source_eligible_;
      const bool new_revision = revisions != self->study_source_revisions_;
      // The priority algorithm reviews after each new eligible episode or
      // guarded weight revision; silence-only updates never alter that TOP.
      if ((new_episode && learn.episode_window_count() == CsiLearning::kEpisodeWindow) || new_revision) {
        ++self->study_source_review_;
        self->study_source_review_seconds_ = static_cast<uint32_t>(esp_timer_get_time() / 1000000LL);
      }
      if (!self->study_source_seen_ || new_episode || new_revision ||
          blocks != self->study_source_blocks_) {
        self->study_snapshot_.capture(learn, noise,
            static_cast<uint32_t>(esp_timer_get_time() / 1000000LL),
            self->study_source_review_, self->study_source_review_seconds_, top_count, top);
        self->study_source_seen_ = true;
        self->study_source_eligible_ = eligible;
        self->study_source_revisions_ = revisions;
        self->study_source_blocks_ = blocks;
      }
      if (third.observation_added) {
        self->priority_bins_[0].store(top[0]);
        self->priority_bins_[1].store(top[1]);
        self->priority_third_bin_.store(top[2], std::memory_order_relaxed);
        self->priority_count_.store(top_count, std::memory_order_release);
        self->learn_observations_.store(static_cast<uint32_t>(self->mvs_3_algorithm_.observation_count()));
        size_t lo = 0;
        for (size_t i = 1; i < CsiLearning::kBins; ++i)
          if (learn.candidate(i) < learn.candidate(lo)) lo = i;
        self->learn_low_.store(lo);
      }
      // Same parsed packet, same clock and shared learning, read-only.
      // MVS2 cannot affect any earlier decision or the quiet/ping policy.
      if (self->motion_mvs2_binary_sensor_ != nullptr) {
        const auto second = self->mvs_2_observer_.process(raw_256, sample_now, learn, noise);
        if (second.motion) {
          self->mvs_2_last_confirmation_ms_.store(self->mvs_2_observer_.last_motion_time(), std::memory_order_relaxed);
          self->mvs_2_confirmation_seen_.store(true, std::memory_order_release);
        }
        const auto &observer = self->mvs_2_observer_;
        uint32_t packed = static_cast<uint32_t>(observer.priority_count());
        if (observer.contrast_ready()) packed |= 4U;
        for (size_t i = 0; i < observer.priority_count(); ++i)
          packed |= static_cast<uint32_t>(observer.priority_bin(i)) << (3U + 6U*i);
        self->mvs_2_selection_.store(packed, std::memory_order_release);
      }
    }
  } else if (self->selected_algorithm_ == CsiAlgorithm::VARIANCE) {
    self->latest_csi_metric_ = self->variance_algorithm_.process(parsed_packet);
  } else {
    self->latest_csi_metric_ = self->absolute_sum_algorithm_.process(parsed_packet);
  }

  self->latest_csi_len_ = self->pipeline_.latest_len();
  self->new_csi_sample_ = self->pipeline_.has_new_sample();
  self->pipeline_.clear_new_sample();
}


void ESPWiFiSensing::dump_config() {
  ESP_LOGCONFIG(TAG, "ESP Wi-Fi Sensing:");
  ESP_LOGCONFIG(TAG, "  Algorithm: %s",
                this->selected_algorithm_ == CsiAlgorithm::MVS ? "MVS" :
                (this->selected_algorithm_ == CsiAlgorithm::VARIANCE ? "Variance" : "Absolute Sum"));
  ESP_LOGCONFIG(TAG, "  Router ping: interval=%u ms (%.2f pings/s)",
                static_cast<unsigned>(this->ping_interval_ms_), 1000.0f / this->ping_interval_ms_);
  ESP_LOGCONFIG(TAG, "  Gain compensation: %s", this->gain_compensation_enabled_ ? "enabled" : "disabled");
  ESP_LOGCONFIG(TAG, "  Threshold: %.2f", this->motion_threshold_);
  ESP_LOGCONFIG(TAG, "  Motion hold: %u ms", static_cast<unsigned>(this->motion_hold_time_ms_));
  if (this->selected_algorithm_ == CsiAlgorithm::MVS) {
    ESP_LOGCONFIG(TAG, "  MVS renewal: fixed 2 peaks per window");
    ESP_LOGCONFIG(TAG, "  CSI 256: primary motion output");
  } else {
    ESP_LOGCONFIG(TAG, "  Adaptive threshold: %s", this->adaptive_threshold_enabled_ ? "enabled" : "disabled");
    ESP_LOGCONFIG(TAG, "  Sigma multiplier: %.2f", this->sigma_multiplier_);
    ESP_LOGCONFIG(TAG, "  Baseline rise: %u ms", static_cast<unsigned>(this->baseline_rise_time_ms_));
    ESP_LOGCONFIG(TAG, "  Baseline fall: %u ms", static_cast<unsigned>(this->baseline_fall_time_ms_));
    ESP_LOGCONFIG(TAG, "  Learning delay: %u ms", static_cast<unsigned>(this->learning_delay_ms_));
    ESP_LOGCONFIG(TAG, "  Warm-up: %u ms", static_cast<unsigned>(this->warmup_time_ms_));
    ESP_LOGCONFIG(TAG, "  Statistics window: %u ms", static_cast<unsigned>(this->statistics_window_ms_));
    ESP_LOGCONFIG(TAG, "  Statistics update: %u ms", static_cast<unsigned>(this->statistics_update_ms_));
    ESP_LOGCONFIG(TAG, "  Debounce: %u", static_cast<unsigned>(this->motion_debounce_));
  }
  LOG_BINARY_SENSOR("  ", "MVS1 Observador", this->motion_3_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "CSI Motion", this->motion_binary_sensor_);
}

}  // namespace esp_wifi_sensing
}  // namespace esphome
