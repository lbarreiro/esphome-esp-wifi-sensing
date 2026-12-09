#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "csi_learning.h"
#include "csi_parser.h"
namespace esphome { namespace esp_wifi_sensing {
// Publish once on readiness or membership change, not changes to ranking,
 // movement ratings or silence weights alone.
inline bool silence_publication_changed(bool old_ready, uint32_t old_count,
    const uint32_t (&old_bins)[3], bool ready, uint32_t count,
    const uint32_t (&bins)[3]) {
  if (old_ready != ready || old_count != count) return true;
  for (uint32_t i = 0; i < count; ++i) {
    bool found = false;
    for (uint32_t j = 0; j < old_count; ++j) found = found || bins[i] == old_bins[j];
    if (!found) return true;
  }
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
    // Even OFF->ON with no CSI callbacks invalidates the partial block.
    if (ping_generation_seen_ && ping_generation != last_ping_generation_) interrupt();
    last_ping_generation_ = ping_generation;
    ping_generation_seen_ = true;
    if(!pings_enabled){interrupt();return;}
    if(!room_quiet){interrupt();return;}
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
    if(pair_count_<kMaxPairs){
      for(size_t i=0;i<kBins;++i){
        const float base=std::max(std::fabs(previous_frame_[i]),0.05f);
        const float delta=std::min(std::fabs(frame[i]-previous_frame_[i])/base,6.5535f);
        samples_[i][pair_count_]=static_cast<uint16_t>(std::lround(delta*10000.0f));
      }
      ++pair_count_;
    }
    ++total_pairs_;
    remember_(frame,mac,channel,format,now);
  }

  void interrupt(){if(block_started_)++interruptions_;pause_();}

  size_t best_qualified_three(const CsiLearning &learning,uint32_t (&bins)[3],
       uint8_t (&movement)[3],float (&weight)[3],float (&variation)[3]) const {
    bins[0]=bins[1]=bins[2]=0; movement[0]=movement[1]=movement[2]=0;
    weight[0]=weight[1]=weight[2]=0; variation[0]=variation[1]=variation[2]=0;
    if(!ready())return 0;
    size_t ranked[kBins]{}; size_t count=0;
    for(size_t i=0;i<kBins;++i){
      if(learning.hits(i)<CsiLearning::kMinHits||learning.candidate(i)<=1.0001f)continue;
      const float v=measured_variation_(i); size_t pos=count;
      while(pos>0){
        const size_t prev=ranked[pos-1]; const float pv=measured_variation_(prev);
        if(pv<v||(pv==v&&prev<i))break;
        ranked[pos]=prev;--pos;
      }
      ranked[pos]=i;++count;
    }
    const size_t shown=std::min<size_t>(count,3);
    for(size_t p=0;p<shown;++p){
      const size_t b=ranked[p];bins[p]=static_cast<uint32_t>(b);
      const float m=std::max(0.0f,std::min(1.0f,learning.candidate(b)-1.0f));
      movement[p]=static_cast<uint8_t>(std::lround(m*5.0f));
      weight[p]=count<=1?1.20f:1.20f-0.20f*static_cast<float>(p)/static_cast<float>(count-1);
      variation[p]=measured_variation_(b);
    }
    return shown;
  }
 private:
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
    const size_t q=static_cast<size_t>(std::ceil(0.90*pair_count_))-1U;
    for(size_t b=0;b<kBins;++b){std::sort(samples_[b],samples_[b]+pair_count_);window_variation_[w][b]=static_cast<float>(samples_[b][q])/10000.0f;}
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
