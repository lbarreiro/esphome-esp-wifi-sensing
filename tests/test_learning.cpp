#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include "csi_learning.h"
#include "csi_timestamp.h"
#include "experimental_mvs_algorithm.h"
#include "csi_noise_learning.h"
#include "csi_study_report.h"
#include "mvs2_observer.h"
#include "study_delivery.h"

using namespace esphome::esp_wifi_sensing;

static void step(CsiLearning &l, uint32_t &now, float value, bool confirm=false, bool held=false) {
  float e[48];
  for (size_t i=0;i<48;++i) e[i] = i<24 ? value : 0.000001f;
  now += 100;
  l.observe(e, now, confirm, held);
}
static void all_step(CsiLearning &l, uint32_t &now, float value, bool confirm=false, bool held=false) {
  float e[48];
  for (size_t i=0;i<48;++i) e[i] = value;
  now += 100;
  l.observe(e, now, confirm, held);
}
static void sparse_step(CsiLearning &l, uint32_t &now, float value, bool confirm=false, bool held=false) {
  float e[48];
  for (size_t i=0;i<48;++i) e[i] = i<6 ? value : 0.000001f;
  now += 100;
  l.observe(e, now, confirm, held);
}
static void varied_step(CsiLearning &l, uint32_t &now, unsigned ep,
                        bool moving, bool confirm=false) {
  float e[48];
  for (size_t i=0;i<48;++i) e[i]=0.000001f;
  if (moving) {
    for (size_t i=0;i<6;++i) e[i]=0.02f;
    if (ep<5) e[6]=0.02f;  // five independent episode hits
    if (ep<4) e[7]=0.02f;  // four hits must not qualify
    e[8]=0.02f;           // strong contrast on all eight episodes
    e[9]=0.004f;          // weaker contrast at the same recurrence
  }
  now+=100;
  l.observe(e,now,confirm,moving);
}
static void varied_episode(CsiLearning &l, uint32_t &now, unsigned ep) {
  for (unsigned i=0;i<15;++i) varied_step(l,now,ep,true,i==5);
  for (unsigned i=0;i<65;++i) varied_step(l,now,ep,false);
}
static void quiet(CsiLearning &l, uint32_t &now, unsigned samples=400) {
  for(unsigned i=0;i<samples;++i) step(l,now,0.000001f);
}
static void episode(CsiLearning &l,uint32_t &now,bool feedback=true) {
  for(unsigned i=0;i<15;++i) step(l,now,0.02f,feedback && i==5,true);
  for(unsigned i=0;i<65;++i) step(l,now,0.000001f,false,true);
}
int main() {
  CsiLearning l; uint32_t now=0;
  quiet(l,now,3200);
  assert(l.ready() && l.episodes()==0 && l.revisions()==0);
  episode(l,now,false); assert(l.episodes()==0 && l.rejected()==1);
  step(l,now,0.02f,true,true); quiet(l,now,30);
  assert(l.episodes()==0); // isolated spike cannot teach a movement episode
  quiet(l,now,100);  // build a fresh pre-motion baseline after that candidate
  episode(l,now); episode(l,now);
  quiet(l,now); assert(l.revisions()==0);
  episode(l,now);
  assert(l.episodes()==3 && l.revisions()==0);
  for(unsigned i=0;i<400;++i) step(l,now,0.000001f,false,true);
  assert(l.revisions()==0); // never revise during the held ON period
  quiet(l,now);
  assert(l.revisions()==0); // no promotion until eight confirmed episodes
  for (unsigned i=0;i<5;++i) episode(l,now);
  assert(l.episode_window_count()==8 && l.revisions()==0);
  quiet(l,now);
  assert(l.revisions()==1);
  float saved[48];
  for(size_t i=0;i<48;++i) {
    saved[i]=l.weights()[i];
    assert(saved[i]>=0.70f && saved[i]<=2.00f);
    // Apply precisely 90% of each learnt delta on the first revision.
    const float expected=1.0f+0.90f*(l.candidate(i)-1.0f);
    assert(std::fabs(saved[i]-expected)<0.0001f);
  }
  assert(saved[0]>saved[47]);
  assert(std::isfinite(l.quiet_jitter()) && l.quiet_jitter()>=0.01f);
  quiet(l,now,10000);
  assert(l.revisions()==1); // time / repeated quiet never reuses old evidence
  for(size_t i=0;i<48;++i) assert(saved[i]==l.weights()[i]);

  for(unsigned batch=0;batch<20;++batch) {
    episode(l,now); episode(l,now); episode(l,now); quiet(l,now,3100);
    for(size_t i=0;i<48;++i) assert(l.weights()[i]>=0.70f && l.weights()[i]<=2.00f);
  }
  const auto count=l.episodes();
  for(unsigned i=0;i<10;++i) step(l,now,0.02f,true,true);
  l.discontinuity(); quiet(l,now);
  assert(l.episodes()==count);
  float invalid[48]{}; invalid[0]=std::numeric_limits<float>::quiet_NaN();
  assert(!l.observe(invalid,now,false,false));

  // A response common to all bins must not inflate all weights together.
  CsiLearning uniform; uint32_t uniform_now=0;
  for (unsigned i=0;i<3200;++i) all_step(uniform,uniform_now,0.000001f);
  for (unsigned n=0;n<8;++n) {
    for (unsigned i=0;i<15;++i) all_step(uniform,uniform_now,0.02f,i==5,true);
    for (unsigned i=0;i<65;++i) all_step(uniform,uniform_now,0.000001f,false,true);
  }
  for (unsigned i=0;i<400;++i) all_step(uniform,uniform_now,0.000001f);
  assert(uniform.revisions()==1);
  // Uniform movement evidence gives uniform weighting, not a false ranking.
  // Weighted temporal jitter normalizes by the sum, so a common scalar does
  // not change the actual MVS-3 score.
  for (size_t i=0;i<48;++i) {
    assert(std::fabs(uniform.candidate(i)-uniform.candidate(0))<0.0001f);
    assert(std::fabs(uniform.weights()[i]-uniform.weights()[0])<0.0001f);
  }

  // Six consistently responsive bins can reach 2.00, while all 48 remain active.
  CsiLearning sparse; uint32_t sparse_now=0;
  for (unsigned i=0;i<3200;++i) sparse_step(sparse,sparse_now,0.000001f);
  for (unsigned n=0;n<8;++n) {
    for (unsigned i=0;i<15;++i) sparse_step(sparse,sparse_now,0.02f,i==5,true);
    for (unsigned i=0;i<65;++i) sparse_step(sparse,sparse_now,0.000001f,false,true);
  }
  for (unsigned i=0;i<400;++i) sparse_step(sparse,sparse_now,0.000001f);
  assert(sparse.revisions()==1);
  assert(sparse.candidate(0)>1.90f);
  assert(sparse.candidate(47)<1.0f);
  assert(std::fabs(sparse.weights()[0]-(1.0f+0.90f*(sparse.candidate(0)-1.0f)))<0.0001f);
  assert(std::fabs(sparse.weights()[47]-0.73f)<0.0001f);

  // Once movement has established the ranking, learning more silence must
  // not move candidates (or weights) when no further episode is confirmed.
  float ranked_candidates[48], ranked_weights[48];
  for (size_t i=0;i<48;++i) {
    ranked_candidates[i]=sparse.candidate(i);
    ranked_weights[i]=sparse.weights()[i];
  }
  const uint32_t initial_quiet=sparse.quiet_blocks();
  for (unsigned i=0;i<1600;++i) sparse_step(sparse,sparse_now,0.0002f);
  assert(sparse.quiet_blocks()>initial_quiet);
  assert(sparse.episodes()==8 && sparse.revisions()==1);
  for (size_t i=0;i<48;++i) {
    assert(sparse.candidate(i)==ranked_candidates[i]);
    assert(sparse.weights()[i]==ranked_weights[i]);
  }

  // One vote per confirmed episode, with five of the last eight required.
  // Recurrence AND motion/quiet contrast matter independently.
  CsiLearning varied; uint32_t varied_now=0;
  for (unsigned i=0;i<3200;++i) all_step(varied,varied_now,0.000001f);
  for (unsigned ep=0;ep<8;++ep) varied_episode(varied,varied_now,ep);
  assert(varied.episode_window_count()==8 && varied.episodes()==8);
  assert(varied.eligible_episodes()==8 && varied.skipped_episodes()==0);
  assert(varied.hits(6)==5 && varied.hits(7)==4);
  assert(varied.hits(8)==8 && varied.hits(9)==8);
  assert(varied.candidate(6)>1.0f);
  assert(std::fabs(varied.candidate(7)-1.0f)<0.0001f);
  assert(varied.recurrent_bins()>=7);
  assert(varied.promoted_bins()>=7);
  assert(varied.candidate(8)>varied.candidate(9));
  assert(varied.candidate(8)>1.90f);
  assert(varied.candidate(47)==0.70f);
  quiet(varied,varied_now);
  assert(varied.revisions()==1);
  assert(std::fabs(varied.weights()[8]-(1.0f+0.90f*(varied.candidate(8)-1.0f)))<0.0001f);
  assert(varied.weights()[8]>1.8f);

  // Silence study validates only after three distributed, quiet blocks.
  CsiNoiseLearning silence;
  ParsedCsiPacket quiet_packet;
  quiet_packet.layout_supported = true;
  quiet_packet.count = CsiLearning::kBins;
  for (size_t i = 0; i < quiet_packet.count; ++i) quiet_packet.subcarriers[i].amplitude = 1.0f;
  const uint8_t quiet_mac[6] = {0, 1, 2, 3, 4, 5};
  for (uint32_t t = 0; t <= 480000; t += 100) {
    silence.observe_packet(quiet_packet, quiet_mac, 1, 0x010000,
                           t, true, true);
  }
  assert(silence.ready() && silence.accepted_blocks() >= 3);
  const uint32_t accepted_before_pause = silence.accepted_blocks();
  silence.interrupt();
  silence.observe_packet(quiet_packet, quiet_mac, 1, 0x010000,
                         480100, false, true);
  assert(silence.accepted_blocks() == accepted_before_pause);
  // Pair validity and OFF->ON without intervening packets.
  CsiNoiseLearning pairs;
  const uint8_t other_mac[6] = {0, 1, 2, 3, 4, 6};
  auto observe_pair = [&](uint32_t t, const uint8_t *mac, uint8_t channel,
                          uint32_t format, uint32_t generation) {
    pairs.observe_packet(quiet_packet, mac, channel, format, t, true, true, generation);
  };
  observe_pair(0, quiet_mac, 1, 1, 1);
  observe_pair(100, quiet_mac, 1, 1, 1);
  assert(pairs.total_pairs()==1);
  observe_pair(200, other_mac, 1, 1, 1);
  observe_pair(300, other_mac, 6, 1, 1);
  observe_pair(400, other_mac, 6, 2, 1);
  observe_pair(600, other_mac, 6, 2, 1); // too late
  observe_pair(620, other_mac, 6, 2, 1); // too early
  assert(pairs.total_pairs()==1);
  observe_pair(700, other_mac, 6, 2, 1);
  assert(pairs.total_pairs()==2);
  observe_pair(800, other_mac, 6, 2, 3); // OFF and ON, no CSI in between
  assert(pairs.total_pairs()==2 && pairs.interruptions()==1);
  observe_pair(900, other_mac, 6, 2, 3);
  assert(pairs.total_pairs()==3);
  quiet_packet.truncated=true;
  observe_pair(1000, other_mac, 6, 2, 3);
  quiet_packet.truncated=false;
  observe_pair(1100, other_mac, 6, 2, 3);
  assert(pairs.total_pairs()==3);
  // Already accepted quiet blocks survive a ping generation change.
  CsiNoiseLearning distributed;
  for (uint32_t t=0;t<=360000;t+=100)
    distributed.observe_packet(quiet_packet,quiet_mac,1,1,t,true,true,1);
  assert(distributed.ready() && distributed.accepted_blocks()==3);
  distributed.observe_packet(quiet_packet,quiet_mac,1,1,360100,true,true,3);
  assert(distributed.accepted_blocks()==3 && distributed.interruptions()==1);
  // HA: initial/PENDING -> validated (even no qualified bins), set changes
  // publish; ranking order changes also publish.
  const uint32_t empty_bins[3]{};
  const uint32_t ab[3]{1,2,0}, ba[3]{2,1,0}, ac[3]{1,3,0};
  assert(study_publication_changed(false,UINT32_MAX,empty_bins,false,0,empty_bins));
  assert(study_publication_changed(false,0,empty_bins,true,0,empty_bins));
  assert(!study_publication_changed(true,0,empty_bins,true,0,empty_bins));
  assert(study_publication_changed(true,0,empty_bins,true,2,ab));
  assert(study_publication_changed(true,2,ab,true,2,ba));
  assert(study_publication_changed(true,2,ab,true,2,ac));
  // The new study measures actual relative log-amplitude changes, not
  // motion candidate votes or the retired 100-120 silence ranking.
  CsiNoiseLearning contrast;
  uint32_t study_now = 0;
  auto study_frame = [&](float log_amplitude, uint32_t eligible, bool in_episode,
                         bool raw_motion, bool pings, uint32_t generation,
                         bool room_quiet = false) {
    for (size_t i = 0; i < quiet_packet.count; ++i)
      quiet_packet.subcarriers[i].amplitude = std::expm1(log_amplitude);
    contrast.observe_study_packet(quiet_packet, quiet_mac, 1, 1, study_now,
        pings, room_quiet, in_episode, raw_motion, eligible, generation);
    study_now += 100;
  };
  // Three valid 2-minute quiet blocks with 2% P90.
  for (uint32_t i = 0; i <= 3600; ++i)
    study_frame(i % 2 ? 1.02f : 1.0f, 0, false, false, true, 1, true);
  assert(contrast.ready() && contrast.accepted_blocks() == 3);
  assert(std::fabs(contrast.silence_variation(0) - 0.02f) < 0.00011f);
  assert(!contrast.study_ready());
  // Raw episode samples alternate between equal 12% upward and slightly
  // smaller downward changes. Quiet tail is excluded from pair collection.
  for (uint32_t ep = 0; ep < 8; ++ep) {
    for (size_t i = 0; i < 10; ++i)
      study_frame(i % 2 ? 1.12f : 1.0f, ep, true, true, true, 1);
    for (size_t i = 0; i < 20; ++i)
      study_frame(1.0f, ep, true, false, true, 1);
    study_frame(1.0f, ep+1, false, false, true, 1);
  }
  assert(contrast.study_ready() && contrast.movement_count() == 8);
  assert(contrast.accepted_movement() == 8);
  assert(std::fabs(contrast.movement_variation(0) - 0.12f) < 0.00011f);
  assert(std::fabs(contrast.quality(contrast.movement_variation(0),
                                    contrast.silence_variation(0)) - 6.0f) < 0.01f);
  assert(std::isfinite(contrast.quality(0.1f, 0.0f)));
  // A rejected episode cannot teach; a ping interruption during an accepted
  // episode invalidates the slot even if many good pairs followed.
  for (size_t i = 0; i < 10; ++i)
    study_frame(i % 2 ? 2.0f : 1.0f, 8, true, true, true, 1);
  study_frame(1.0f, 8, false, false, true, 1);
  assert(contrast.accepted_movement() == 8);
  for (size_t i = 0; i < 10; ++i)
    study_frame(i % 2 ? 2.0f : 1.0f, 8, true, true, true, 1);
  for (size_t i = 0; i < 10; ++i)
    study_frame(i % 2 ? 2.0f : 1.0f, 8, true, true, true, 3);
  study_frame(1.0f, 9, false, false, true, 3);
  assert(contrast.accepted_movement() == 8 && contrast.movement_count() == 7);
  // Very short episodes cannot establish a P90.
  for (size_t i = 0; i < 3; ++i)
    study_frame(i % 2 ? 2.0f : 1.0f, 9, true, true, true, 3);
  study_frame(1.0f, 10, false, false, true, 3);
  assert(contrast.accepted_movement() == 8 && contrast.movement_count() == 6);

  CsiStudyData report{};
  assert(report.classification() == "PENDENTE");
  report.ready = true;
  report.count = 4;
  report.actual_count = 3;
  report.actual[0] = 15; report.actual[1] = 14; report.actual[2] = 31;
  report.rows[0] = {15, 0.12f, 0.02f};
  report.rows[1] = {14, 0.10f, 0.005f};
  report.rows[2] = {31, 0.09f, 0.003f};
  report.rows[3] = {38, 0.07f, 0.005f};
  assert(report.classification() == "31: 9|0.3|30 # 14: 10|0.5|20 # 38: 7|0.5|14");
  assert(report.report().find("COINCIDENCIA TOP: 2/3 (66.7%)") != std::string::npos);
  assert(report.report().find("TOP ATUAL:        15, 14, 31") != std::string::npos);
  assert(report.report().find("TOP EXPERIMENTAL: 31, 14, 38") != std::string::npos);
  CsiStudySnapshot snapshot;
  CsiStudyData read{};
  uint32_t version = 0;
  assert(!snapshot.read(read, version));
  snapshot.capture(varied, contrast, 123, 1, 123, 3, report.actual);
  assert(snapshot.read(read, version) && read.ready && read.eligible == 8);
  assert(read.count == varied.recurrent_bins());
  for (uint32_t i = 0; i < read.count; ++i) assert(varied.hits(read.rows[i].bin) >= 5);
  assert(!snapshot.read(read, version));
  assert(read.actual_count == 3 && read.actual[0] == 15 && read.review == 1);
  // Even all 48 qualified rows fit the normal ntfy text limit.
  report.count = 48;
  for (uint32_t i = 0; i < 48; ++i) report.rows[i] = {i, 6.5535f, 0.0f};
  assert(report.report().size() < 3500);

  for (size_t i = 0; i < quiet_packet.count; ++i) quiet_packet.subcarriers[i].amplitude = 1.0f;
  Mvs3Priority movement_ranked;
  assert(movement_ranked.refresh(varied));
  size_t expected_movement[3]{};
  size_t expected_count=0;
  for (size_t i=0;i<48;++i) {
    if (varied.hits(i)<5 || varied.candidate(i)<=1.0001f) continue;
    size_t pos=0;
    while (pos<expected_count &&
           (varied.candidate(expected_movement[pos])>varied.candidate(i) ||
            (varied.candidate(expected_movement[pos])==varied.candidate(i) &&
             expected_movement[pos]<i))) ++pos;
    if (pos>=3) continue;
    if (expected_count<3) ++expected_count;
    for (size_t j=expected_count-1;j>pos;--j) expected_movement[j]=expected_movement[j-1];
    expected_movement[pos]=i;
  }
  assert(movement_ranked.active_count()==expected_count);
  for(size_t j=0;j<movement_ranked.active_count();++j) {
    const size_t selected_bin=movement_ranked.top_bin(j);
    assert(varied.hits(selected_bin)>=5);  // mandatory movement eligibility
    assert(selected_bin==expected_movement[j]); // silence cannot reorder eligible carriers
  }

  // MVS2 ranks the SAME qualified candidates using independently measured
  // contrast. Deliberately give unqualified bin 7 the greatest contrast.
  CsiNoiseLearning ranked_contrast;
  uint32_t rank_time=0;
  auto rank_frame = [&](bool high, bool moving, uint32_t eligible) {
    for (size_t i=0;i<48;++i) {
      float delta = i==0 ? 0.0f : 0.02f;
      if (moving) delta = i==0 ? 0.0f : i==7 ? 0.40f : i==9 ? 0.25f : i==8 ? 0.20f : i==6 ? 0.15f : 0.04f;
      quiet_packet.subcarriers[i].amplitude = std::expm1(1.0f + (high ? delta : 0.0f));
    }
    ranked_contrast.observe_study_packet(quiet_packet,quiet_mac,1,1,rank_time,true,!moving,moving,moving,eligible,1);
    rank_time += 100;
  };
  for (uint32_t i=0;i<=3600;++i) rank_frame(i%2,false,0);
  for (uint32_t ep=0;ep<8;++ep) {
    for (unsigned i=0;i<12;++i) rank_frame(i%2,true,ep);
    rank_frame(false,false,ep+1);
  }
  assert(ranked_contrast.study_ready());
  assert(ranked_contrast.movement_variation(0)==0 && ranked_contrast.silence_variation(0)==0);
  Mvs2Priority quality_priority;
  assert(quality_priority.refresh(varied,ranked_contrast));
  assert(quality_priority.contrast_ready() && quality_priority.active_count()==3);
  assert(quality_priority.top_bin(0)==9 && quality_priority.top_bin(1)==8 && quality_priority.top_bin(2)==6);
  assert(!quality_priority.refresh(varied,ranked_contrast)); // no extra vote from time/silence
  float quality_energy[48]{},quality_weights[48]{};
  for (size_t i=0;i<48;++i) quality_weights[i]=1.0f;
  for (size_t i=0;i<quality_priority.active_count();++i) quality_energy[quality_priority.top_bin(i)]=1.0f;
  assert(std::fabs(quality_priority.combined_energy(quality_energy,quality_weights)-0.70f)<0.0001f);

  // Priority depends on movement evidence, not on silence readiness.
  Mvs3Priority priority;
  assert(!priority.refresh(CsiLearning{}));
  assert(!priority.active());
  float energy[48]{}, unit_weights[48]{};
  for (size_t i=0;i<48;++i) unit_weights[i]=1.0f;
  assert(std::fabs(priority.combined_energy(energy,unit_weights))<0.00001f);
  assert(priority.refresh(varied));
  assert(priority.active());
  assert(priority.active_count()==3); // third qualifying bin joins 70/30
  Mvs3Priority before_silence;
  assert(before_silence.refresh(varied));
  assert(before_silence.active_count()==priority.active_count());
  for (size_t j=0;j<priority.active_count();++j)
    assert(before_silence.top_bin(j)==priority.top_bin(j));
  bool selected[48]{};
  for (size_t j=0;j<priority.active_count();++j) {
    const auto b=priority.top_bin(j);
    assert(b<48 && !selected[b]);
    selected[b]=true;
    assert(varied.hits(b)>=5 && varied.candidate(b)>1.0f);
  }
  // A full two-or-three-member group contributes 70% of total energy,
  // regardless of how quiet the remaining 46 or 45 bins are.
  for (size_t i=0;i<48;++i) energy[i]=selected[i] ? 1.0f : 0.0f;
  assert(std::fabs(priority.combined_energy(energy,unit_weights)-0.70f)<0.0001f);
  // A response on any selected bin, including the optional third, contributes
  // to the same single 70/30 decision metric.
  for (size_t i=0;i<48;++i) energy[i]=0.0f;
  energy[priority.top_bin(2)]=1.0f;
  assert(std::fabs(priority.combined_energy(energy,unit_weights)-0.70f/3.0f)<0.0001f);
  for (size_t i=0;i<48;++i) energy[i]=selected[i] ? 0.0f : 1.0f;
  assert(std::fabs(priority.combined_energy(energy,unit_weights)-0.30f)<0.0001f);
  for (size_t i=0;i<48;++i) energy[i]=1.0f;
  assert(std::fabs(priority.combined_energy(energy,unit_weights)-1.0f)<0.0001f);

  // Explicit weighted 70/30 split: internal learned weights change the
  // average within each group, never the group's 70% / 30% budget.
  float unequal_weights[48];
  for (size_t i=0;i<48;++i) unequal_weights[i]=selected[i] ? 1.9f : 0.72f;
  for (size_t i=0;i<48;++i) energy[i]=selected[i] ? 1.0f : 0.0f;
  assert(std::fabs(priority.combined_energy(energy,unequal_weights)-0.70f)<0.0001f);
  for (size_t i=0;i<48;++i) energy[i]=selected[i] ? 0.0f : 1.0f;
  assert(std::fabs(priority.combined_energy(energy,unequal_weights)-0.30f)<0.0001f);

  // The one decision metric is the unrestricted 70/30 score; a single
  // selected carrier contributes without a separate simultaneous Top2 gate.
  float individual[48]{};
  for (size_t i=0;i<48;++i) individual[i]=0.000001f;
  const auto first_bin=priority.top_bin(0);
  individual[first_bin]=0.06f;
  const float unrestricted_70 = priority.combined_energy(individual,unit_weights,true);
  const float ordinary_48 = priority.combined_energy(individual,unit_weights,false);
  assert(unrestricted_70 > ordinary_48 * 5.0f);
  assert(std::fabs(priority.combined_energy(individual,unit_weights,false)
                   -(0.06f+47.0f*0.000001f)/48.0f)<0.00001f);
  // Rolling out former hits causes a previously useful bin to return
  // toward neutral, rather than being permanently rewarded or discarded.
  for (unsigned ep=8;ep<16;++ep) varied_episode(varied,varied_now,ep);
  assert(varied.hits(6)==0 && varied.hits(7)==0);
  assert(std::fabs(varied.candidate(6)-1.0f)<0.0001f);
  assert(std::fabs(varied.candidate(7)-0.70f)<0.0001f);
  assert(varied.hits(8)==8);

  // The raw episode gate still requires six responding bins to learn.
  // After eight episodes, two consistent bins can become priority bins
  // even if the other four vary on every episode; one is NOT sufficient.
  auto run_exact_group = [](unsigned fixed) {
    CsiLearning learn;
    uint32_t clock=0;
    float energy[48]{};
    for(unsigned k=0;k<3200;++k) {
      for(size_t i=0;i<48;++i) energy[i]=0.000001f;
      clock+=100;
      learn.observe(energy,clock,false,false);
    }
    for(unsigned ep=0;ep<8;++ep) {
      for(unsigned t=0;t<15;++t) {
        for(size_t i=0;i<48;++i) energy[i]=0.000001f;
        for(size_t i=0;i<fixed;++i) energy[i]=0.02f;
        for(size_t j=0;j<6-fixed;++j)
          energy[fixed+ep*(6-fixed)+j]=0.02f;
        clock+=100;
        learn.observe(energy,clock,t==5,true);
      }
      for(unsigned t=0;t<65;++t) {
        for(size_t i=0;i<48;++i) energy[i]=0.000001f;
        clock+=100;
        learn.observe(energy,clock,false,false);
      }
    }
    assert(learn.eligible_episodes()==8 && learn.episode_window_count()==8);
    Mvs3Priority path;
    assert(path.refresh(learn)==(fixed>=2));
    assert(path.active()==(fixed>=2));
    assert(path.active_count()==(fixed>=2 ? (fixed>=3 ? 3U : 2U) : 0U));
    if(fixed>=2) {
      for(size_t i=0;i<2;++i) {
        assert(path.top_bin(i)<fixed);
        assert(learn.hits(path.top_bin(i))==8);
      }
      // Next eight eligible episodes respond only on a NEW pair.
      // Use fresh bins 38-43, which cannot overlap the initially cycling bins.
      // The old pair becomes invalid at four old votes; the new pair
      // becomes qualified at five votes. Switching happens without a
      // guarded revision, with a brief 48-bin fallback while <2 qualify.
      bool suspended=false, reactivated=false;
      const uint32_t revision_at_selection=learn.revisions();
      for(unsigned ep=0;ep<8;++ep) {
        for(unsigned t=0;t<15;++t) {
          for(size_t i=0;i<48;++i) energy[i]=0.000001f;
          for(size_t i=38;i<44;++i) energy[i]=0.02f;
          clock+=100;
          learn.observe(energy,clock,t==5,true);
          const bool changed=path.refresh(learn);
          if(changed && !path.active()) suspended=true;
          if(changed && path.active() && path.top_bin(0)>=38) reactivated=true;
        }
        for(unsigned t=0;t<65;++t) {
          for(size_t i=0;i<48;++i) energy[i]=0.000001f;
          clock+=100;
          learn.observe(energy,clock,false,false);
          const bool changed=path.refresh(learn);
          if(changed && !path.active()) suspended=true;
          if(changed && path.active() && path.top_bin(0)>=38) reactivated=true;
        }
        if(ep==3) {
          assert(!suspended && path.active()); // incumbents remain at 4/8
          assert(learn.hits(path.top_bin(0))==4 && learn.hits(path.top_bin(1))==4);
          assert(path.top_bin(0)<38 && path.top_bin(1)<38);
        }
        if(ep==4) {
          assert(reactivated && path.active()); // new 5/8 carriers replace incumbents below 4/8
          assert(path.top_bin(0)>=38 && path.top_bin(1)>=38);
          assert(learn.hits(0)<4 && learn.hits(1)<4);
        }
      }
      assert(!suspended && reactivated && path.active());
      assert(path.active_count()==3); // three new qualified bins are now used
      assert(learn.revisions()==revision_at_selection);
      assert(learn.recurrent_bins()>=2);
      assert(!path.refresh(learn)); // silence cannot churn the pair

    }
  };
  run_exact_group(1);
  run_exact_group(2);
  run_exact_group(3);

  // Dynamic third bin: exactly two qualify first, a third reaches 5/8,
  // then it falls to 4/8 (retained) and below 4/8 (removed) while the
  // original pair stays qualified. 70/30 remains active throughout.
  CsiLearning dynamic; uint32_t dynamic_now=0;
  float dynamic_energy[48]{};
  for (unsigned i=0;i<3200;++i) {
    for (size_t b=0;b<48;++b) dynamic_energy[b]=0.000001f;
    dynamic_now+=100;
    dynamic.observe(dynamic_energy,dynamic_now,false,false);
  }
  Mvs3Priority dynamic_path;
  for (unsigned ep=0;ep<18;++ep) {
    for (unsigned sample=0;sample<15;++sample) {
      for (size_t b=0;b<48;++b) dynamic_energy[b]=0.000001f;
      dynamic_energy[0]=dynamic_energy[1]=0.02f;
      const bool third=(ep>=8 && ep<13);
      if (third) dynamic_energy[2]=0.02f;
      for (unsigned b=0;b<(third ? 3U : 4U);++b)
        dynamic_energy[3+((ep*4+b)%44)]=0.02f;
      dynamic_now+=100;
      dynamic.observe(dynamic_energy,dynamic_now,sample==5,true);
      dynamic_path.refresh(dynamic);
    }
    for (unsigned sample=0;sample<65;++sample) {
      for (size_t b=0;b<48;++b) dynamic_energy[b]=0.000001f;
      dynamic_now+=100;
      dynamic.observe(dynamic_energy,dynamic_now,false,false);
      dynamic_path.refresh(dynamic);
    }
    if (ep==7) {
      assert(dynamic_path.active() && dynamic_path.active_count()==2);
      assert(dynamic_path.top_bin(0)<2 && dynamic_path.top_bin(1)<2);
    }
    if (ep==12) {
      assert(dynamic_path.active() && dynamic_path.active_count()==3);
      assert(dynamic_path.top_bin(2)==2);
    }
    if (ep==16) {
      assert(dynamic_path.active() && dynamic_path.active_count()==3);
      assert(dynamic_path.top_bin(2)==2 && dynamic.hits(2)==4);
    }
    if (ep==17) {
      assert(dynamic_path.active() && dynamic_path.active_count()==2);
      assert(dynamic.hits(2)<4);
    }
  }

  // An RF-noisy bin and an isolated spike MUST NOT be credited as motion.
  // Both are observed alongside genuinely responsive bins in eight episodes.
  CsiLearning noisy_hits; uint32_t noisy_hits_now=0;
  for (unsigned i=0;i<3200;++i) all_step(noisy_hits,noisy_hits_now,0.000001f);
  auto noisy_step = [&](bool moving, unsigned j, bool confirm) {
    float e[48]{};
    for (size_t k=0;k<48;++k) e[k]=0.000001f;
    e[10]=0.001f; // always noisy, already elevated before the movement
    if (moving) {
      for (size_t k=0;k<6;++k) e[k]=0.02f;
      e[11]=j==0 ? 0.02f : 0.000001f; // one spike, never sustained
      e[12]=0.005f; // valid modest contrast, repeated on every episode
    }
    noisy_hits_now+=100;
    noisy_hits.observe(e,noisy_hits_now,confirm,moving);
  };
  for (unsigned n=0;n<25;++n) noisy_step(false,n,false);
  for (unsigned ep=0;ep<8;++ep) {
    for (unsigned j=0;j<15;++j) noisy_step(true,j,j==5);
    for (unsigned j=0;j<65;++j) noisy_step(false,j,false);
  }
  assert(noisy_hits.eligible_episodes()==8);
  assert(noisy_hits.hits(10)==0); // noise was not a quiet -> movement transition
  assert(noisy_hits.hits(11)==0); // lone spike was rejected
  assert(noisy_hits.hits(12)==8 && noisy_hits.candidate(12)>1.0f);
  assert(noisy_hits.last_transition_bins()>=7);

  // CSI callback timestamps can be slightly ahead of the ESPHome loop, but
  // genuine packet age and uint32 millis() rollover must still work.
  assert(csi_elapsed_or_zero(1000U, 1001U)==0U);
  assert(csi_elapsed_or_zero(1000U, 999U)==1U);
  assert(csi_elapsed_or_zero(6001U, 1000U)==5001U);
  assert(csi_elapsed_or_zero(10U, UINT32_MAX-9U)==20U);

  // A stationary but high-noise room must bootstrap without a fixed gate.
  CsiLearning noisy; uint32_t noisy_now=0;
  for (unsigned i=0; i<800; ++i) step(noisy,noisy_now,0.0005f);
  assert(noisy.ready() && noisy.quiet_blocks()>=6);
  // A single RF spike every four seconds must not erase the whole block.
  CsiLearning bursty; uint32_t burst_now=0;
  for (unsigned i=0; i<1200; ++i)
    step(bursty,burst_now,(i%40==39) ? 0.02f : 0.000001f);
  assert(bursty.ready() && bursty.quiet_blocks()>=6);
  // Sustained high-energy ambiguity cannot silently teach the baseline
  // after a quiet reference has already been established.
  const uint32_t before_bursts=bursty.quiet_blocks();
  for (unsigned i=0; i<200; ++i) step(bursty,burst_now,0.02f);
  assert(bursty.quiet_blocks()==before_bursts);

  // Reproduce noisy stationary CSI: 25-50% of observations fall below
  // the obsolete minimum-envelope threshold, with no motion/hold/gaps.
  CsiLearning realistic; uint32_t realistic_now=0;
  for (unsigned i=0; i<1200; ++i) {
    const float e = (i%11==0 ? 0.12f : (i%5==0 ? 0.055f :
        (i%3==0 ? 0.032f : 0.020f))) / 24.0f;
    step(realistic, realistic_now, e);
  }
  assert(realistic.ready() && realistic.quiet_blocks()>=6);
  assert(realistic.hold_resets()==0 && realistic.discontinuities()==0);

  // Unsigned elapsed time works across millis() rollover.
  CsiLearning wrap; uint32_t clock=UINT32_MAX-20000;
  quiet(wrap,clock,400); assert(wrap.ready());

  // Startup requires elapsed time AND samples and resists a short burst.
  MvsStartupCalibration startup, independent, sparse_startup, restarted, wrapped;
  startup.set_samples(20);
  float q=0.02f, other_q=0.02f, sparse_q=0.02f, reset_q=0.02f, wrap_q=0.02f;
  for (uint32_t t=0;t<=600;++t) {
    bool ready = startup.observe(t<100 ? 1.0f : 0.01f,t*100,q);
    assert(ready==(t==600));
    independent.observe(0.03f,t*100,other_q);
    if(t<300) sparse_startup.observe(0.01f,t*1000,sparse_q);
    if(t==300) restarted.discontinuity();
    restarted.observe(0.01f,t*100,reset_q);
    wrapped.observe(0.01f,UINT32_MAX-30000U+t*100U,wrap_q);
  }
  assert(std::fabs(q-0.01f)<1e-6f && std::fabs(other_q-0.03f)<1e-6f);
  assert(!sparse_startup.ready() && !restarted.ready() && wrapped.ready());
  for(uint32_t t=601;t<=900;++t) restarted.observe(0.01f,t*100,reset_q);
  assert(restarted.ready());
  MvsAlgorithm boot_primary; ExperimentalMvsAlgorithm boot_third;
  ParsedCsiPacket boot_packet{}; boot_packet.layout_supported=true; boot_packet.count=48;
  bool detected_primary=false, detected_third=false;
  for(uint32_t t=0;t<900;++t) {
    const bool moving=t<100 || (t>=800 && t<850);
    for(size_t i=0;i<48;++i) boot_packet.subcarriers[i].amplitude=
      std::expm1(2.0f + (moving ? 0.5f*std::sin(i*0.55f+t*0.37f) : 0.0f));
    const auto p=boot_primary.process(boot_packet,t*100);
    const auto e=boot_third.process(boot_packet,t*100);
    if(t<=600) assert(!p.ready && !e.ready && !p.motion && !e.motion);
    if(t<800) assert(!p.motion && !e.motion);
    else { detected_primary |= p.motion; detected_third |= e.motion; }
  }
  assert(boot_primary.calibration_ready() && boot_third.calibration_ready());
  assert(detected_primary && detected_third);
  // MVS1 must be able to wake the pings from naturally sparse valid CSI.
  // Identical 3-second gaps in active mode must still reset the profile.
  {
    MvsAlgorithm passive, active;
    ParsedCsiPacket p{}; p.layout_supported=true; p.count=48;
    for(size_t i=0;i<48;++i) p.subcarriers[i].amplitude=std::expm1(2.0f);
    for(uint32_t tick=0;tick<=650;++tick) {
      passive.process(p,tick*100U);
      active.process(p,tick*100U);
    }
    assert(passive.calibration_ready() && active.calibration_ready());
    bool passive_detected=false;
    for(uint32_t j=0;j<10;++j) {
      for(size_t i=0;i<48;++i) {
        const float delta=((i%2)==(j%2)) ? 0.6f : -0.6f;
        p.subcarriers[i].amplitude=std::expm1(2.0f+delta);
      }
      const uint32_t time=68000U+j*3000U;
      const auto a=active.process(p,time,true);
      const auto b=passive.process(p,time,false);
      assert(!a.motion);
      if(j<4) assert(!b.motion);
      passive_detected |= b.motion;
    }
    assert(passive_detected && passive.calibration_ready());
    const uint32_t last=passive.last_motion_time();
    // Transition back to active must not renew the hold from a mode-change
    // transient or discard an already completed startup calibration.
    passive.process(p,98000U,true);
    passive.process(p,98100U,true);
    assert(passive.calibration_ready());
    assert(passive.last_motion_time()==last);
    // A changed layout remains a discontinuity even when pings are OFF.
    MvsAlgorithm layout;
    for(uint32_t tick=0;tick<=650;++tick) layout.process(p,tick*100U);
    for(uint32_t j=0;j<8;++j) {
      p.count=(j%2==0)?48:49;
      assert(!layout.process(p,68000U+j*3000U,false).motion);
    }
    assert(layout.calibration_ready());
  }
  // Exercise actual C++ MVS-3 with neutral weights against the reference.
  MvsAlgorithm primary; ExperimentalMvsAlgorithm third;
  ParsedCsiPacket packet{}; packet.layout_supported=true; packet.count=48;
  for(uint32_t t=0;t<2600;++t) {
    for(size_t i=0;i<48;++i) packet.subcarriers[i].amplitude =
      std::expm1(2.0f + 0.05f*std::sin(float(i)) +
        ((t>=1000 && t<1050) ? 0.5f*std::sin(i*0.55f+t*0.37f) : 0.0f));
    auto p=primary.process(packet,t*100), e=third.process(packet,t*100);
    assert(p.motion==e.motion);
    if(t>30) assert(std::fabs(p.score-e.score)<0.001f);
  }
  assert(third.learning().episodes()==1);
  assert(third.learning().revisions()==0);
  // Diagnostic counters distinguish the selected Top 2 from the number of
  // observations where 70/30 was actually applied.
  assert(third.scored_observations()>0);
  assert(third.priority_metric_observations()==0);
  assert(third.last_confirmation_route()==1); // no qualified group: global 48-bin fallback

  // Isolation regression: run the reference MVS-256 both alone and beside
  // a training MVS-3. Its score, ON/OFF and timing must remain IDENTICAL,
  // including after MVS-3 revises its internal weights.
  MvsAlgorithm reference_alone, reference_beside;
  ExperimentalMvsAlgorithm adaptive, learned_alone;
  Mvs2Observer shadow, quality_shadow;
  bool quality_active = false;
  bool revised=false, used_unrestricted_70_while_quiet=false;
  for(uint32_t t=0;t<13800;++t) {
    const bool moving=t>=600 && ((t-600)%1600 >= 400 && (t-600)%1600 < 450);
    for(size_t i=0;i<48;++i) packet.subcarriers[i].amplitude =
      std::expm1(2.0f + 0.05f*std::sin(float(i)) +
        (moving ? 0.5f*std::sin(i*0.55f+t*0.37f) : 0.0f));
    const auto a=reference_alone.process(packet,t*100);
    const auto learned_control=learned_alone.process(packet,t*100);
    const bool qualified_before=adaptive.priority_active();
    const uint32_t metric_count_before=adaptive.priority_metric_observations();
    const auto e=adaptive.process(packet,t*100);
    const auto shadow_result=shadow.process(packet,t*100,adaptive.learning(),adaptive.noise_learning());
    quality_shadow.process(packet,t*100,adaptive.learning(),ranked_contrast);
    quality_active |= quality_shadow.contrast_ready() && quality_shadow.priority_active();
    // Exact parity while no contrast measurements exist. Even after revisions.
    assert(shadow_result.ready==e.ready && shadow_result.motion==e.motion);
    assert(shadow_result.score==e.score && shadow_result.observation_added==e.observation_added);
    assert(shadow.last_motion_time()==adaptive.last_motion_time());
    assert(shadow.priority_count()==adaptive.priority_count());
    for (size_t i=0;i<shadow.priority_count();++i) assert(shadow.priority_bin(i)==adaptive.priority_bin(i));

    assert(adaptive.last_confirmation_route()<=2); // only 48-bin or global 70/30 route
    // On a quiet observation, 70/30 must still be used if Top2 is valid.
    // This fails under the old simultaneous-response restriction.
    if (qualified_before && !moving && adaptive.priority_active() &&
        adaptive.priority_metric_observations()>metric_count_before)
      used_unrestricted_70_while_quiet=true;
    const auto b=reference_beside.process(packet,t*100);
    // Also prove the reverse: running MVS1 beside MVS-3 cannot change
    // the learned branch's state, score or its 48 learned weights.
    assert(learned_control.ready==e.ready);
    assert(learned_control.motion==e.motion);
    assert(learned_control.score==e.score);
    assert(learned_control.observation_count==e.observation_count);
    assert(learned_alone.scored_observations()==adaptive.scored_observations());
    assert(learned_alone.priority_metric_observations()==adaptive.priority_metric_observations());
    assert(adaptive.priority_metric_observations()<=adaptive.scored_observations());
    assert(learned_alone.last_confirmation_route()==adaptive.last_confirmation_route());
    assert(learned_alone.learning().episodes()==adaptive.learning().episodes());
    assert(learned_alone.learning().revisions()==adaptive.learning().revisions());
    for(size_t i=0;i<CsiLearning::kBins;++i)
      assert(learned_alone.learning().weights()[i]==adaptive.learning().weights()[i]);
    assert(a.ready==b.ready);
    assert(a.motion==b.motion);
    assert(a.observation_added==b.observation_added);
    assert(a.observation_count==b.observation_count);
    assert(a.score==b.score);
    if(adaptive.learning().revisions()>0) {
      revised=true;
      assert(!e.motion); // committing/reseeding weights never creates motion
      assert(std::isfinite(e.score));
    }
  }
  assert(revised && adaptive.learning().episodes()==8);
  assert(adaptive.learning().revisions()==1);
  assert(used_unrestricted_70_while_quiet);
  assert(quality_active);
  static_assert(sizeof(Mvs2Observer) < 5000, "Observer must not duplicate the large CSI training buffers");
  // Retry tests: same frozen payload, acknowledgement, reboot suppression,
  // missed exact boundary, queue bound and millis wraparound.
  StudyDelivery delivery;
  const auto slot = StudyDelivery::slot(2026,12,22,6);
  assert(slot==StudyDelivery::slot(2026,12,22,11));
  assert(slot+1==StudyDelivery::slot(2026,12,22,12));
  assert(delivery.enqueue(slot,0,"frozen"));
  assert(!delivery.enqueue(slot,0,"duplicate"));
  assert(delivery.begin(100));
  assert(!delivery.begin(101));
  assert(delivery.complete(false,200)==0);
  assert(delivery.body()=="frozen");
  assert(!delivery.begin(200+StudyDelivery::kRetryMs-1));
  assert(delivery.begin(200+StudyDelivery::kRetryMs));
  assert(delivery.complete(true,300201)==slot);
  assert(!delivery.begin(300202));
  StudyDelivery rebooted;
  assert(!rebooted.enqueue(slot,slot,"already sent"));
  for (uint32_t i=1;i<=4;++i) assert(rebooted.enqueue(slot+i,slot,"next"));
  assert(rebooted.full() && !rebooted.enqueue(slot+5,slot,"overflow"));
  assert(rebooted.begin(UINT32_MAX-100));
  assert(rebooted.complete(false,UINT32_MAX-50)==0);
  assert(!rebooted.begin(100));
  assert(rebooted.begin(StudyDelivery::kRetryMs));
  assert(rebooted.complete(true,StudyDelivery::kRetryMs)==slot+1);
  assert(rebooted.enqueue(slot+5,slot+1,"recovered"));
  std::puts("C++ MVS1/MVS3 isolation, MVS2 parity/quality, and report retries: PASS");
}
