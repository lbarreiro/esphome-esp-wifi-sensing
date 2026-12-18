#pragma once

#include <atomic>
#include <cstdio>
#include <string>
#include "csi_noise_learning.h"

namespace esphome { namespace esp_wifi_sensing {

struct CsiStudyRow {
  uint32_t bin{0};
  float movement{0}, silence{0};
  float quality() const { return CsiNoiseLearning::quality(movement, silence); }
};

struct CsiStudyData {
  bool ready{false};
  uint32_t eligible{0}, measured{0}, recent{0}, blocks{0};
  uint32_t at_seconds{0}, review{0}, review_seconds{0};
  uint32_t actual_count{0}, actual[3]{};
  uint32_t count{0};
  CsiStudyRow rows[CsiLearning::kBins]{};

  uint32_t experimental_top(uint32_t (&bins)[3]) const {
    uint32_t chosen[3]{}, n = 0;
    if (!ready) return 0;
    for (uint32_t i = 0; i < count; ++i) {
      // Larger contrast first. Break ties by absolute motion and then bin.
      uint32_t pos = 0;
      while (pos < n) {
        const auto &a = rows[chosen[pos]], &b = rows[i];
        if (b.quality() > a.quality() ||
            (b.quality() == a.quality() && (b.movement > a.movement ||
             (b.movement == a.movement && b.bin < a.bin)))) break;
        ++pos;
      }
      if (pos >= 3) continue;
      if (n < 3) ++n;
      for (uint32_t j = n - 1; j > pos; --j) chosen[j] = chosen[j-1];
      chosen[pos] = i;
    }
    for (uint32_t i = 0; i < n; ++i) bins[i] = rows[chosen[i]].bin;
    return n;
  }

  static std::string compact(float value) {
    char buf[32]{};
    std::snprintf(buf, sizeof(buf), "%.2f", value);
    std::string s(buf);
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s;
  }

  std::string classification() const {
    if (!ready) return "PENDENTE";
    uint32_t bins[3]{};
    const uint32_t n = experimental_top(bins);
    if (!n) return "SEM 5/8";
    std::string text;
    for (uint32_t i = 0; i < n; ++i) {
      for (uint32_t j = 0; j < count; ++j) {
        const auto &r = rows[j];
        if (r.bin != bins[i]) continue;
        if (!text.empty()) text += " # ";
        text += std::to_string(r.bin) + ": " + compact(100.0f*r.movement) + "|" +
            compact(100.0f*r.silence) + "|" + compact(r.quality());
        break;
      }
    }
    return text;
  }

  static std::string ids(const uint32_t (&bins)[3], uint32_t n) {
    if (!n) return "INATIVO";
    std::string s;
    for (uint32_t i = 0; i < n; ++i) {
      if (i) s += ", ";
      s += std::to_string(bins[i]);
    }
    return s;
  }

  std::string report() const {
    char line[128]{};
    std::string result = "MVS3 | ESTUDO MOVIMENTO/SILENCIO\n\n";
    std::snprintf(line, sizeof(line),
        "EPISODIOS VALIDOS: %u (medidos: %u; janela: %u/8)\nBLOCOS SILENCIO: %u\n\n",
        static_cast<unsigned>(eligible), static_cast<unsigned>(measured),
        static_cast<unsigned>(recent), static_cast<unsigned>(blocks));
    result += line;
    result += "TOP ATUAL:        " + ids(actual, actual_count) + "\n";
    uint32_t bins[3]{};
    const uint32_t n = experimental_top(bins);
    result += "TOP EXPERIMENTAL: " + (ready ? ids(bins, n) : std::string("PENDENTE")) + "\n\n";
    if (!ready) {
      result += "PENDENTE: precisa de 8 episodios elegiveis, 5 medidos na janela e 3 blocos de silencio.";
      return result;
    }
    result += "PORT.  MOVIMENTO  SILENCIO  QUALIDADE\n";
    for (uint32_t i = 0; i < count; ++i) {
      const auto &r = rows[i];
      std::snprintf(line, sizeof(line), "%4u %10.2f %9.2f %10.2f\n",
          static_cast<unsigned>(r.bin), 100.0f*r.movement, 100.0f*r.silence, r.quality());
      result += line;
    }
    if (!count) result += "SEM PORTADORAS 5/8\n";
    unsigned matches = 0;
    for (uint32_t i = 0; i < actual_count; ++i)
      for (uint32_t j = 0; j < n; ++j)
        if (actual[i] == bins[j]) ++matches;
    if (actual_count) {
      std::snprintf(line, sizeof(line), "\nCOINCIDENCIA TOP: %u/%u (%.1f%%)\n",
          matches, static_cast<unsigned>(actual_count), 100.0f*matches/actual_count);
      result += line;
    } else result += "\nCOINCIDENCIA TOP: N/D\n";
    if (n == 1) result += "TOP experimental: apenas 1 candidata; grupo requer 2.\n";
    result += "Movimento/silencio em %; qualidade = M/max(S, 0.01%).\n"
              "Apenas estudo; TOP operacional inalterado.";
    return result;
  }
};

// The Wi-Fi callback publishes only at evidence changes. All formatting and
// ranking run in the ESPHome loop, never inside the callback. Atomic cells
// and an even/odd version protect a coherent bounded snapshot on both tasks.
class CsiStudySnapshot {
 public:
  void capture(const CsiLearning &learn, const CsiNoiseLearning &noise,
      uint32_t now, uint32_t review, uint32_t review_seconds,
      uint32_t actual_count, const uint32_t (&actual)[3]) {
    version_.fetch_add(1);
    eligible_.store(learn.eligible_episodes());
    measured_.store(noise.accepted_movement());
    recent_.store(static_cast<uint32_t>(noise.movement_count()));
    blocks_.store(noise.accepted_blocks());
    at_seconds_.store(now);
    review_.store(review);
    review_seconds_.store(review_seconds);
    actual_count_.store(actual_count);
    for (size_t i = 0; i < 3; ++i) actual_[i].store(actual[i]);
    const bool ready = noise.study_ready() && learn.episode_window_count() == CsiLearning::kEpisodeWindow;
    ready_.store(ready);
    uint32_t n = 0;
    if (ready) {
      for (size_t i = 0; i < CsiLearning::kBins; ++i) {
        if (!CsiNoiseLearning::qualified(learn, i)) continue;
        rows_[n].bin.store(static_cast<uint32_t>(i));
        rows_[n].movement.store(noise.movement_variation(i));
        rows_[n].silence.store(noise.silence_variation(i));
        ++n;
      }
    }
    count_.store(n);
    version_.fetch_add(1);
  }

  bool read(CsiStudyData &out, uint32_t &last_version) const {
    const uint32_t version = version_.load();
    if ((version & 1U) || version == last_version) return false;
    CsiStudyData next{};
    next.ready = ready_.load();
    next.eligible = eligible_.load();
    next.measured = measured_.load();
    next.recent = recent_.load();
    next.blocks = blocks_.load();
    next.at_seconds = at_seconds_.load();
    next.review = review_.load();
    next.review_seconds = review_seconds_.load();
    next.actual_count = actual_count_.load();
    for (size_t i = 0; i < 3; ++i) next.actual[i] = actual_[i].load();
    next.count = count_.load();
    for (uint32_t i = 0; i < next.count; ++i) {
      next.rows[i] = {rows_[i].bin.load(), rows_[i].movement.load(), rows_[i].silence.load()};
    }
    if (version_.load() != version) return false;
    out = next;
    last_version = version;
    return true;
  }
 private:
  struct AtomicRow {
    std::atomic<uint32_t> bin{0};
    std::atomic<float> movement{0}, silence{0};
  };
  std::atomic<uint32_t> version_{0}, eligible_{0}, measured_{0}, recent_{0}, blocks_{0};
  std::atomic<uint32_t> at_seconds_{0}, review_{0}, review_seconds_{0}, count_{0}, actual_count_{0};
  std::atomic<uint32_t> actual_[3]{};
  std::atomic<bool> ready_{false};
  AtomicRow rows_[CsiLearning::kBins]{};
};

} }
