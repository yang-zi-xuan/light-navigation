#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>

namespace g1_joint {
using Gid = std::array<uint8_t, 24>;

// C ABI with JointSample in joint_feedback_input.py. wall/steady are the native
// callback times for this exact tick. source is the unmodified DDS source time.
struct Sample {
  int64_t steady{}, wall{}, source{};
  uint64_t generation{};
  uint32_t tick{};
  uint8_t mode{}, machine{};
  char gid[49]{};
  float angles[29]{};
  uint32_t writers{}, matches{}, advances{};
  char reference_gid[49]{};
};

inline void encode_gid(const Gid &gid, char (&out)[49]) {
  if (std::any_of(gid.begin(), gid.end(), [](uint8_t v) { return v != 0; }))
    for (size_t k = 0; k < gid.size(); ++k)
      std::snprintf(out + 2 * k, 3, "%02x", static_cast<unsigned>(gid[k]));
}

inline bool forward(uint32_t current, uint32_t previous) {
  const auto delta = uint32_t(current - previous);
  return delta > 0 && delta < 0x80000000u;
}
inline bool equal_angles(const Sample &a, const Sample &b) {
  return a.mode == b.mode && a.machine == b.machine &&
         std::equal(a.angles, a.angles + 29, b.angles);
}

// Only three independent, recent reference ticks are needed. A mismatching
// joint/mode invalidates all prior votes. Duplicate packets cannot add votes.
struct Agreement {
  uint64_t reference = 0;
  uint32_t last_tick = 0;
  std::array<int64_t, 3> timestamps{};
  int64_t reject_until = 0;

  void compare(uint64_t ref, uint32_t tick, bool equal, int64_t sample_time, int64_t now, int64_t freshness) {
    if (reference != ref) {
      *this = Agreement{};
      reference = ref;
    }
    if (!equal) {
      timestamps.fill(0);
      reject_until = now + freshness;
      return;
    }
    if (sample_time < reject_until || (timestamps.back() && !forward(tick, last_tick))) return;
    timestamps = {timestamps[1], timestamps[2], sample_time};
    last_tick = tick;
  }
  uint32_t votes(int64_t now, int64_t freshness) const {
    return static_cast<uint32_t>(std::count_if(timestamps.begin(), timestamps.end(),
        [&](int64_t t) { return t && now - t <= freshness; }));
  }
};

struct Slot {
  Sample packet;
  bool contradiction = false;
};
struct Writer {
  Sample sample;
  int64_t last_packet = 0;
  bool qualified = false;
  std::array<Slot,512> history{};
  Agreement agreement;
  // Eight 50-ms buckets compare recent advancing sample rates, ignoring
  // identical ticks. Bucket timestamps prevent old counts surviving an outage.
  struct Bucket { int64_t id = -1; uint32_t count = 0; };
  std::array<Bucket,8> rate{};
  void advanced(int64_t now) {
    const auto id = now / 50000000;
    auto &b = rate[id % rate.size()];
    if (b.id != id) b = {id, 0};
    ++b.count;
  }
  uint32_t advances(int64_t now) const {
    const auto id = now / 50000000;
    uint32_t n = 0;
    for (const auto &b : rate)
      if (b.id >= 0 && id - b.id < static_cast<int64_t>(rate.size())) n += b.count;
    return n;
  }
  Slot *at_tick(uint32_t tick) {
    auto &slot = history[tick % history.size()];
    return slot.packet.generation == sample.generation && slot.packet.tick == tick ? &slot : nullptr;
  }
  bool valid(int64_t now, int64_t freshness) const {
    return qualified && sample.gid[0] && now - sample.steady <= freshness &&
           sample.mode == 0 && std::all_of(sample.angles, sample.angles + 29, [](float a) { return std::isfinite(a); });
  }
};

class SourceTracking {
 public:
  explicit SourceTracking(int64_t freshness, bool two_topics) : fresh_(freshness), two_(two_topics) {}

  void observe(unsigned index, const Gid &gid, Sample packet) {
    const auto now = packet.steady;
    auto &topic = topics_.at(index);
    auto &writers = topic.writers;
    if (!writers.count(gid)) {
      for (auto it = writers.begin(); it != writers.end();) {
        if (now - it->second.last_packet > fresh_) it = writers.erase(it);
        else ++it;
      }
      if (writers.size() >= 4) {
        topic.overflow_until = now + fresh_;
        return;
      }
    }
    auto &writer = writers[gid];
    writer.last_packet = now;
    auto &last = writer.sample;
    // Check duplicates against their original joint values even when delivered
    // after a more recent tick. A contradictory duplicate cannot support this tick.
    if (last.generation) {
      if (auto *seen = writer.at_tick(packet.tick)) {
        if (now - seen->packet.steady <= fresh_) {
          if (!equal_angles(seen->packet, packet)) {
            seen->contradiction = true;
            correlate(index, writer, packet.tick, now);
          }
          if (packet.mode == last.mode && packet.machine == last.machine) return;
        }
      }
    }
    const bool same_mode = last.steady && packet.mode == last.mode && packet.machine == last.machine;
    if (same_mode && packet.tick == last.tick) return;
    if (same_mode && packet.source > 0 && last.source > 0 && packet.source < last.source &&
        now - last.steady <= fresh_) return;
    const bool reset = !same_mode || !forward(packet.tick, last.tick);
    if (reset) {
      packet.generation = ++generation_;
      encode_gid(gid, packet.gid);
      writer.qualified = false;
      writer.agreement = {};
      writer.rate = {};
    } else {
      packet.generation = last.generation;
      std::copy(std::begin(last.gid), std::end(last.gid), std::begin(packet.gid));
      writer.qualified = true;
      writer.advanced(now);
    }
    last = packet;
    writer.history[packet.tick % writer.history.size()] = {packet, false};
    correlate(index, writer, packet.tick, now);
  }

  // 0 absent/stale, 1 selected, 2 ambiguous, 3 missing GID, 4 unqualified,
  // 5 high-rate data disagrees with a trusted low-rate sample.
  int latest(unsigned index, int64_t now, Sample &out) {
    auto &topic = topics_.at(index);
    if (now < topic.overflow_until) return 2;
    std::array<Writer*,4> active{};
    size_t n = 0;
    for (auto &entry : topic.writers)
      if (now - entry.second.last_packet <= fresh_) active[n++] = &entry.second;
    if (!n) return 0;
    Writer *ref = index == 0 ? reference(now) : nullptr;
    if (n == 1) {
      auto &w = *active[0];
      // One delivered writer already has an unambiguous identity. The low-rate
      // topic can sample different angles at the same millisecond tick. Its exact
      // matches arbitrate between competing high-rate writers only.
      export_sample(w, ref, now, n, out);
      if (!out.gid[0]) return 3;
      if (now - out.steady > fresh_) return 0;
      return w.qualified ? 1 : 4;
    }
    if (!ref) return 2;
    Writer *previous = nullptr, *fastest = nullptr;
    bool conflict = false;
    for (size_t i = 0; i < n; ++i) {
      auto &w = *active[i];
      if (!w.valid(now, fresh_) || w.agreement.reference != ref->sample.generation) continue;
      if (now < w.agreement.reject_until) conflict = true;
      if (w.agreement.votes(now, agreement_window_ns_) != 3) continue;
      if (w.sample.generation == chosen_generation_) previous = &w;
      if (!fastest || w.advances(now) > fastest->advances(now)) fastest = &w;
    }
    if (!fastest) return conflict ? 5 : 2;
    // Retain the current proven writer unless another delivers at least 50%
    // more advancing ticks and exceeds its count by at least five.
    Writer *selected = fastest;
    if (previous) {
      const auto a = fastest->advances(now), b = previous->advances(now);
      if (a < b + 5 || 2*a < 3*b) selected = previous;
    }
    chosen_generation_ = selected->sample.generation;
    export_sample(*selected, ref, now, n, out);
    return 1;
  }

 private:
  struct Topic {
    std::map<Gid,Writer> writers;
    int64_t overflow_until = 0;
  };
  Writer *reference(int64_t now) {
    if (!two_ || now < topics_[1].overflow_until) return nullptr;
    Writer *ref = nullptr;
    for (auto &entry : topics_[1].writers) {
      if (now - entry.second.last_packet > fresh_) continue;
      if (ref) return nullptr;
      ref = &entry.second;
    }
    return ref && ref->valid(now, fresh_) ? ref : nullptr;
  }
  void correlate(unsigned index, Writer &sender, uint32_t tick, int64_t now) {
    auto *ref = reference(now);
    if (!ref) return;
    const auto *low = ref->at_tick(tick);
    if (!low || now - low->packet.steady > fresh_ || low->packet.mode != 0 ||
        !std::all_of(low->packet.angles, low->packet.angles + 29, [](float a) { return std::isfinite(a); })) return;
    auto compare = [&](Writer &high) {
      const auto *slot = high.at_tick(tick);
      if (!slot || now - slot->packet.steady > fresh_) return;
      high.agreement.compare(ref->sample.generation, tick, !slot->contradiction && !low->contradiction &&
                             equal_angles(slot->packet, low->packet),
                             std::min(slot->packet.steady, low->packet.steady), now, fresh_);
    };
    if (index == 0) compare(sender);
    else for (auto &entry : topics_[0].writers) compare(entry.second);
  }
  void export_sample(const Writer &w, const Writer *ref, int64_t now, size_t n, Sample &out) {
    out = w.sample;
    out.writers = static_cast<uint32_t>(n);
    out.advances = w.advances(now);
    if (ref && w.agreement.reference == ref->sample.generation) {
      out.matches = w.agreement.votes(now, agreement_window_ns_);
      std::copy(std::begin(ref->sample.gid),std::end(ref->sample.gid),std::begin(out.reference_gid));
    }
  }
  // Sparse exact tick coincidences establish source identity. A separate, much
  // shorter deadline gates all live inputs and the low-rate referee every poll.
  static constexpr int64_t agreement_window_ns_ = 1000000000;
  int64_t fresh_;
  bool two_;
  std::array<Topic,2> topics_;
  uint64_t generation_ = 0, chosen_generation_ = 0;
};
}  // namespace g1_joint
