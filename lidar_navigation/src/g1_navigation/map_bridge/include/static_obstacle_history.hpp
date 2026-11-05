#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <stdexcept>
#include <unordered_map>
#include <vector>
namespace g1_navigation {
struct StaticHistoryConfig {
  double resolution_m{0.1};
  int promote_frames{20};
  double promote_span_s{5.0};
  int clear_frames{8};
  double clear_span_s{2.0};
  double free_max_gap_s{0.5}, candidate_ttl_s{30.0};
  std::size_t max_confirmed_voxels{10000000}, max_candidates{200000},
      max_free_evidence{200000};
  std::size_t max_frame_points{60000}, sweep_quota{2048};
  bool valid() const {
    return std::isfinite(resolution_m) && resolution_m > 0 &&
           promote_frames >= 2 && std::isfinite(promote_span_s) &&
           promote_span_s > 0 && clear_frames >= 2 &&
           std::isfinite(clear_span_s) && clear_span_s > 0 &&
           std::isfinite(free_max_gap_s) && free_max_gap_s > 0 &&
           std::isfinite(candidate_ttl_s) && candidate_ttl_s > promote_span_s &&
           max_confirmed_voxels > 0 && max_confirmed_voxels <= 10000000 &&
           max_candidates > 0 && max_candidates <= 2000000 &&
           max_free_evidence > 0 && max_free_evidence <= 2000000 &&
           max_frame_points > 0 && max_frame_points <= 1000000 &&
           sweep_quota > 0;
  }
};
struct HistoryRayEvidence {
  double x, y, z;
  bool hit;
  bool admit_hit{true}; // Frame-only acquisition qualification, never stored globally.
};
// Permanent storage retains actual world XYZ support, without cloud frames or
// per-voxel lifetime timestamps. Different heights remain independently
// clearable.
struct HistoryVoxelKey {
  int32_t x, y, z;
  bool operator==(const HistoryVoxelKey &o) const {
    return x == o.x && y == o.y && z == o.z;
  }
  bool operator<(const HistoryVoxelKey &o) const {
    return x != o.x ? x < o.x : y != o.y ? y < o.y : z < o.z;
  }
};
struct HistoryVoxelHash {
  std::size_t operator()(const HistoryVoxelKey &k) const {
    std::size_t h = std::hash<int32_t>{}(k.x);
    h ^= std::hash<int32_t>{}(k.y) + 0x9e3779b9U + (h << 6) + (h >> 2);
    return h ^ (std::hash<int32_t>{}(k.z) + 0x9e3779b9U + (h << 6) + (h >> 2));
  }
};
class StaticObstacleHistory {
public:
  struct Evidence {
    int64_t first_ns{0}, last_ns{0};
    uint32_t frames{0};
  };
  struct Update {
    bool accepted{false};
    std::size_t promoted{0}, cleared{0}, rejected_capacity{0},
        invalid_points{0};
  };
  explicit StaticObstacleHistory(const StaticHistoryConfig &c) : config_(c) {
    if (!c.valid())
      throw std::invalid_argument(
          "Invalid static obstacle history configuration");
    // Fixed recent-table capacity keeps sweep iterators valid on insertion.
    candidates_.reserve(c.max_candidates);
    free_.reserve(c.max_free_evidence);
    candidate_sweep_ = candidates_.end();
    free_sweep_ = free_.end();
  }
  Update observe(int64_t stamp, const std::vector<HistoryRayEvidence> &points) {
    Update result;
    if (stamp <= 0 || points.size() > config_.max_frame_points)
      return result;
    std::unordered_map<HistoryVoxelKey, uint8_t, HistoryVoxelHash> frame;
    frame.reserve(points.size());
    for (const auto &p : points) {
      HistoryVoxelKey k;
      if (!quantize(p.x, p.y, p.z, k)) {
        ++result.invalid_points;
        continue;
      }
      frame[k] |= p.hit ? (2U | (p.admit_hit ? 4U : 0U)) : 1U;
    }
    std::unique_lock<std::shared_mutex> lock(mutex_);
    if (stamp <= last_stamp_ns_)
      return result;
    last_stamp_ns_ = stamp;
    result.accepted = true;
    sweep(candidates_, candidate_sweep_, stamp, config_.candidate_ttl_s);
    sweep(free_, free_sweep_, stamp, config_.free_max_gap_s);
    for (const auto &e : frame) {
      const auto &key = e.first;
      auto confirmed = confirmed_.find(key);
      if (e.second & 2U) {
        eraseKey(free_, free_sweep_, key); // Same-scan hit wins over free.
        if (confirmed != confirmed_.end())
          continue;
        // Unqualified real hits still beat same-frame free and reset a stored
        // support's negative run, but cannot accumulate candidate evidence.
        if (!(e.second & 4U))
          continue;
        auto candidate = candidates_.find(key);
        if (confirmed_.size() >= config_.max_confirmed_voxels ||
            (candidate == candidates_.end() &&
             candidates_.size() >= config_.max_candidates)) {
          ++result.rejected_capacity;
          continue;
        }
        if (candidate == candidates_.end())
          candidate = candidates_.emplace(key, Evidence{}).first;
        auto &s = candidate->second;
        if (s.last_ns && seconds(stamp - s.last_ns) > config_.candidate_ttl_s)
          s = {};
        if (!s.first_ns)
          s.first_ns = stamp;
        s.last_ns = stamp;
        if (s.frames < UINT32_MAX)
          ++s.frames;
        if (s.frames >= static_cast<uint32_t>(config_.promote_frames) &&
            seconds(stamp - s.first_ns) >= config_.promote_span_s) {
          confirmed_.insert(key);
          erase(candidates_, candidate_sweep_, candidate);
          ++revision_;
          ++result.promoted;
        }
      } else {
        eraseKey(candidates_, candidate_sweep_, key);
        if (confirmed == confirmed_.end())
          continue;
        auto negative = free_.find(key);
        if (negative == free_.end()) {
          if (free_.size() >= config_.max_free_evidence) {
            ++result.rejected_capacity;
            continue;
          }
          negative = free_.emplace(key, Evidence{}).first;
        }
        auto &s = negative->second;
        if (!s.last_ns || seconds(stamp - s.last_ns) > config_.free_max_gap_s)
          s = {};
        if (!s.first_ns)
          s.first_ns = stamp;
        s.last_ns = stamp;
        if (s.frames < UINT32_MAX)
          ++s.frames;
        if (s.frames >= static_cast<uint32_t>(config_.clear_frames) &&
            seconds(stamp - s.first_ns) >= config_.clear_span_s) {
          confirmed_.erase(confirmed);
          erase(free_, free_sweep_, negative);
          ++revision_;
          ++result.cleared;
        }
      }
    }
    return result;
  }
  // Window [min_x,min_y,max_x,max_y) in metres. No global projection/hash copy.
  // Work is bounded by X ranges and XYZ supports in this XY window; a dense
  // multi-height window can still require visiting all ten million supports.
  std::vector<std::array<double, 2>>
  projection(double min_z, double max_z,
             const std::array<double, 4> &window) const {
    std::vector<std::array<double, 2>> out;
    if (!std::isfinite(min_z) || !std::isfinite(max_z) || min_z > max_z)
      return out;
    for (double b : window)
      if (!std::isfinite(b))
        return out;
    if (window[2] <= window[0] || window[3] <= window[1])
      return out;
    const auto edge = [&](double v) {
      return std::ceil(v / config_.resolution_m - 1e-7);
    };
    const double ax = edge(window[0]), ay = edge(window[1]),
                 bx = edge(window[2]) - 1, by = edge(window[3]) - 1;
    if (ax < INT32_MIN || ay < INT32_MIN || bx > INT32_MAX || by > INT32_MAX ||
        bx < ax || by < ay)
      return out;
    const int64_t w = static_cast<int64_t>(bx - ax + 1),
                  h = static_cast<int64_t>(by - ay + 1);
    if (w > 6001 || h > 6001)
      throw std::invalid_argument("History projection window exceeds 600m");
    std::vector<uint8_t> cells((w * h + 7) / 8, 0);
    std::shared_lock<std::shared_mutex> lock(mutex_);
    for (int64_t x = static_cast<int64_t>(ax); x <= static_cast<int64_t>(bx);
         ++x) {
      auto it = confirmed_.lower_bound(
          {static_cast<int32_t>(x), static_cast<int32_t>(ay), INT32_MIN});
      while (it != confirmed_.end() && it->x == x && it->y <= by) {
        const auto &k = *it;
        const double z = k.z * config_.resolution_m;
        if (z >= min_z && z <= max_z) {
          const auto cell =
              static_cast<std::size_t>((x - static_cast<int64_t>(ax)) +
                                       (k.y - static_cast<int64_t>(ay)) * w);
          const uint8_t mask = static_cast<uint8_t>(1U << (cell & 7U));
          if (!(cells[cell >> 3U] & mask)) {
            cells[cell >> 3U] |= mask;
            out.push_back(
                {k.x * config_.resolution_m, k.y * config_.resolution_m});
          }
        }
        ++it;
      }
    }
    return out;
  }
  std::size_t size() const {
    std::shared_lock<std::shared_mutex> l(mutex_);
    return confirmed_.size() + candidates_.size();
  }
  std::size_t confirmedCount() const {
    std::shared_lock<std::shared_mutex> l(mutex_);
    return confirmed_.size();
  }
  std::size_t candidateCount() const {
    std::shared_lock<std::shared_mutex> l(mutex_);
    return candidates_.size();
  }
  std::size_t freeEvidenceCount() const {
    std::shared_lock<std::shared_mutex> l(mutex_);
    return free_.size();
  }
  uint64_t revision() const {
    std::shared_lock<std::shared_mutex> l(mutex_);
    return revision_;
  }
  int64_t sourceStamp() const {
    std::shared_lock<std::shared_mutex> l(mutex_);
    return last_stamp_ns_;
  }
  static std::size_t recordPayloadBytes() { return sizeof(HistoryVoxelKey); }

private:
  using Recent =
      std::unordered_map<HistoryVoxelKey, Evidence, HistoryVoxelHash>;
  static double seconds(int64_t ns) { return ns * 1e-9; }
  bool quantize(double x, double y, double z, HistoryVoxelKey &k) const {
    const auto index = [&](double v, int32_t &o) {
      const double q = std::round(v / config_.resolution_m);
      if (!std::isfinite(q) || q < INT32_MIN || q > INT32_MAX)
        return false;
      o = static_cast<int32_t>(q);
      return true;
    };
    return index(x, k.x) && index(y, k.y) && index(z, k.z);
  }
  static void erase(Recent &t, Recent::iterator &cursor,
                    Recent::iterator found) {
    if (cursor == found)
      cursor = t.erase(found);
    else
      t.erase(found);
  }
  static void eraseKey(Recent &t, Recent::iterator &cursor,
                       const HistoryVoxelKey &k) {
    auto f = t.find(k);
    if (f != t.end())
      erase(t, cursor, f);
  }
  void sweep(Recent &t, Recent::iterator &cursor, int64_t stamp, double ttl) {
    std::size_t remaining = std::min(config_.sweep_quota, t.size());
    while (remaining-- && !t.empty()) {
      if (cursor == t.end())
        cursor = t.begin();
      auto current = cursor++;
      if (seconds(stamp - current->second.last_ns) > ttl)
        erase(t, cursor, current);
    }
  }
  StaticHistoryConfig config_;
  mutable std::shared_mutex mutex_;
  std::set<HistoryVoxelKey> confirmed_;
  Recent candidates_, free_;
  Recent::iterator candidate_sweep_, free_sweep_;
  uint64_t revision_{0};
  int64_t last_stamp_ns_{0};
};
} // namespace g1_navigation
