#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "csi_learning.h"
#include "csi_parser.h"
namespace esphome { namespace esp_wifi_sensing {
// Publish only on readiness, membership or ranking order changes.
inline bool study_publication_changed(bool old_ready, uint32_t old_count,
    const uint32_t (&old_bins)[3], bool ready, uint32_t count,
    const uint32_t (&bins)[3]) {
  if (old_ready != ready || old_count != count) return true;
  for (uint32_t i = 0; i < count; ++i)
    if (old_bins[i] != bins[i]) return true;
  return false;
}

class CsiNoiseLearning {
 public:
  static constexpr size_t kBins=CsiLearning::kBins, kWindows=12, kMaxPairs=128;
  static constexpr uint32_t kPairMinMs=50, kPairMaxMs=150, kWindowMs=10000, kBlockMs=120000, kMinPairs=25;
  static constexpr size_t kMinWindows=8, kRequiredBlocks=3;
  bool ready() const { return accepted_blocks_>=kRequiredBlocks; }
  uint32_t accepted_blocks() const { return accepted_blocks_; }
  uint32_t provisional_blocks() const { return std::min<uint32_t>(accepted_blocks_,kRequiredBlocks); }
  uint32_t current_valid_windows() const { return current_valid_windows_; }
  uint32_t interruptions() const { return interruptions_; }
  uint32_t total_pairs() const { return total_pairs_; }

  void observe_packet(const ParsedCsiPacket &packet,const uint8_t *mac,uint8_t channel,uint32_t format,
                      uint32_t now,bool pings_enabled,bool room_quiet,uint32_t ping_generation=0) {
    check_generation_(ping_generation);
    if(!pings_enabled || !room_quiet){interrupt();return;}
    float frame[kBins]{};
    if(mac==nullptr||!make_frame_(packet,frame)){have_previous_=false;return;}
    if(!block_started_)begin_block_(now);
    advance_to_(now);
    const uint32_t dt=static_cast<uint32_t>(now-previous_ms_);
    const bool same=have_previous_&&std::memcmp(mac,previous_mac_,6)==0&&
        channel==previous_channel_&&format==previous_format_;
    if(!same){remember_(frame,mac,channel,format,now);return;}
    if(dt<kPairMinMs)return;
    if(dt>kPairMaxMs){remember_(frame,mac,channel,format,now);return;}
    // A pair belongs to a single 10 s window of the current block.
    const uint32_t previous_elapsed = static_cast<uint32_t>(previous_ms_-block_started_ms_);
    if(previous_elapsed>=kBlockMs || previous_elapsed/kWindowMs!=current_window_){
      remember_(frame,mac,channel,format,now);return;
    }
    store_pair_(frame);
    ++total_pairs_;
    remember_(frame,mac,channel,format,now);
  }

  // The study reuses the quiet sample buffer while a raw movement episode
  // is active. Only an independently eligible episode can commit its P90.
  // Never label the two-minute binary-sensor hold as movement.
  void observe_study_packet(const ParsedCsiPacket &packet, const uint8_t *mac,
      uint8_t channel, uint32_t format, uint32_t now, bool pings_enabled,
      bool room_quiet, bool in_episode, bool raw_motion, uint32_t eligible,
      uint32_t ping_generation) {
    check_generation_(ping_generation);
    if (!pings_enabled) interrupt();
    if (eligible != last_eligible_) {
      const size_t slot = (eligible - 1U) % CsiLearning::kEpisodeWindow;
      movement_valid_[slot] = pings_enabled && motion_started_ &&
          pair_count_ >= kMinMovementPairs;
      if (movement_valid_[slot]) {
        ++accepted_movement_;
        for (size_t i = 0; i < kBins; ++i)
          movement_history_[slot][i] = percentile90_(i);
      }
      last_eligible_ = eligible;
      motion_started_ = false;
      pause_();
    }
    if (in_episode) {
      if (!episode_seen_) {
        interrupt();
        motion_started_ = pings_enabled;
      }
      episode_seen_ = true;
      if (!motion_started_ || !pings_enabled) return;
      if (!raw_motion) { have_previous_ = false; return; }
      float frame[kBins]{};
      if (!mac || !make_frame_(packet, frame)) { have_previous_ = false; return; }
      const uint32_t dt = static_cast<uint32_t>(now - previous_ms_);
      const bool same = have_previous_ && std::memcmp(mac, previous_mac_, 6) == 0 &&
          channel == previous_channel_ && format == previous_format_;
      if (same && dt < kPairMinMs) return;
      if (same && dt <= kPairMaxMs) store_pair_(frame);
      remember_(frame, mac, channel, format, now);
      return;
    }
    if (episode_seen_) {
      // Any remaining partial samples belong to a rejected/skipped episode.
      motion_started_ = false;
      episode_seen_ = false;
      pause_();
    }
    observe_packet(packet, mac, channel, format, now, pings_enabled,
                   room_quiet, ping_generation);
  }

  void interrupt() {
    if (block_started_) ++interruptions_;
    motion_started_ = false;
    pause_();
  }

  static constexpr size_t kMinMovementPairs = 5, kMinMovementEpisodes = 5;
  // Both quantities are a fraction of the prior log-amplitude; P90 per
  // episode/window, followed by a median across recent eligible measurements.
  static constexpr float kSilenceFloor = 0.0001f;  // 1 quantization step.
  size_t movement_count() const {
    size_t n = 0;
    for (bool valid : movement_valid_) n += valid;
    return n;
  }
  uint32_t accepted_movement() const { return accepted_movement_; }
  bool study_ready() const { return ready() && movement_count() >= kMinMovementEpisodes; }
  float movement_variation(size_t b) const {
    float v[CsiLearning::kEpisodeWindow]{};
    size_t n = 0;
    for (size_t i = 0; i < CsiLearning::kEpisodeWindow; ++i)
      if (movement_valid_[i]) v[n++] = movement_history_[i][b] / 10000.0f;
    if (!n) return 0;
    std::sort(v, v + n);
    return n % 2 ? v[n/2] : (v[n/2-1] + v[n/2]) * 0.5f;
  }
  float silence_variation(size_t b) const { return measured_variation_(b); }
  static float quality(float movement, float silence) {
    return movement / std::max(silence, kSilenceFloor);
  }
  static bool qualified(const CsiLearning &learning, size_t i) {
    return learning.episode_window_count() == CsiLearning::kEpisodeWindow &&
        learning.hits(i) >= CsiLearning::kMinHits && learning.candidate(i) > 1.0001f;
  }
 private:
  // 8 x 48 uint16_t (768 bytes), reusing the 48 x 128 quiet pair buffer.
  uint16_t movement_history_[CsiLearning::kEpisodeWindow][kBins]{};
  bool movement_valid_[CsiLearning::kEpisodeWindow]{};
  bool episode_seen_{false}, motion_started_{false};
  uint32_t last_eligible_{0}, accepted_movement_{0};
  void check_generation_(uint32_t generation) {
    if (ping_generation_seen_ && generation != last_ping_generation_) interrupt();
    last_ping_generation_ = generation;
    ping_generation_seen_ = true;
  }
  void store_pair_(const float (&frame)[kBins]) {
    if (pair_count_ >= kMaxPairs) return;
    for (size_t i = 0; i < kBins; ++i) {
      const float base = std::max(std::fabs(previous_frame_[i]), 0.05f);
      const float delta = std::min(std::fabs(frame[i] - previous_frame_[i]) / base, 6.5535f);
      samples_[i][pair_count_] = static_cast<uint16_t>(std::lround(delta * 10000.0f));
    }
    ++pair_count_;
  }
  uint16_t percentile90_(size_t bin) {
    const size_t q = static_cast<size_t>(std::ceil(0.90 * pair_count_)) - 1U;
    std::sort(samples_[bin], samples_[bin] + pair_count_);
    return samples_[bin][q];
  }
  float previous_frame_[kBins]{}, block_history_[kRequiredBlocks][kBins]{};
  uint8_t previous_mac_[6]{},previous_channel_{0};
  uint32_t previous_format_{0},previous_ms_{0},pair_count_{0};
  uint16_t samples_[kBins][kMaxPairs]{};
  float window_variation_[kWindows][kBins]{};
  bool window_valid_[kWindows]{};
  uint32_t accepted_blocks_{0},interruptions_{0},total_pairs_{0},block_started_ms_{0};
  uint32_t current_window_{0},current_valid_windows_{0},history_next_{0},history_count_{0};
  bool have_previous_{false},block_started_{false};
  bool ping_generation_seen_{false};
  uint32_t last_ping_generation_{0};
  static bool make_frame_(const ParsedCsiPacket&p,float (&f)[kBins]){
    if(!p.layout_supported||p.truncated||p.count<kBins||p.count>ParsedCsiPacket::kMaxSubcarriers)return false;
    float sums[kBins]{};uint16_t counts[kBins]{};
    for(size_t i=0;i<p.count;++i){const size_t b=(i*kBins)/p.count;sums[b]+=std::log1pf(p.subcarriers[i].amplitude);++counts[b];}
    for(size_t i=0;i<kBins;++i){if(!counts[i])return false;f[i]=sums[i]/static_cast<float>(counts[i]);}
    return true;
  }
  void remember_(const float (&f)[kBins],const uint8_t*m,uint8_t ch,uint32_t fmt,uint32_t now){
    for(size_t i=0;i<kBins;++i)previous_frame_[i]=f[i];
    std::memcpy(previous_mac_,m,6);previous_channel_=ch;previous_format_=fmt;previous_ms_=now;have_previous_=true;
  }
  void begin_block_(uint32_t now){
    block_started_=true;block_started_ms_=now;current_window_=0;current_valid_windows_=0;pair_count_=0;
    for(size_t w=0;w<kWindows;++w){window_valid_[w]=false;for(size_t b=0;b<kBins;++b)window_variation_[w][b]=0;}
  }
  void pause_(){block_started_=false;have_previous_=false;pair_count_=0;}
  void advance_to_(uint32_t now){
    if(!block_started_){begin_block_(now);return;}
    const uint32_t elapsed=static_cast<uint32_t>(now-block_started_ms_);
    if(elapsed>=kBlockMs){finish_window_(current_window_);finish_block_();begin_block_(now);return;}
    const uint32_t target=elapsed/kWindowMs;
    while(current_window_<target&&current_window_<kWindows){finish_window_(current_window_);++current_window_;pair_count_=0;}
  }
  void finish_window_(uint32_t w){
    if(w>=kWindows||pair_count_<kMinPairs)return;
    for(size_t b=0;b<kBins;++b) window_variation_[w][b] = percentile90_(b) / 10000.0f;
    window_valid_[w]=true;++current_valid_windows_;
  }
  void finish_block_(){
    if(current_valid_windows_>=kMinWindows){
      for(size_t b=0;b<kBins;++b){
        float v[kWindows]{};size_t n=0;for(size_t w=0;w<kWindows;++w)if(window_valid_[w])v[n++]=window_variation_[w][b];
        std::sort(v,v+n);block_history_[history_next_][b]=n%2==0?(v[n/2-1]+v[n/2])*0.5f:v[n/2];
      }
      history_next_=(history_next_+1U)%kRequiredBlocks;if(history_count_<kRequiredBlocks)++history_count_;
      if(accepted_blocks_<UINT32_MAX)++accepted_blocks_;
    }
  }
  float measured_variation_(size_t b) const {
    if (!ready()) return 0;
    float values[kRequiredBlocks]{};
    for (size_t i = 0; i < kRequiredBlocks; ++i) values[i] = block_history_[i][b];
    std::sort(values, values + kRequiredBlocks);
    return values[1];
  }
};
} }
