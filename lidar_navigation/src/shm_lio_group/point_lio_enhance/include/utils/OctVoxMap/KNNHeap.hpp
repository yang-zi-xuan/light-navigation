#pragma once

#include <array>
#include <cstdint>
#include <cstring>

namespace LI2Sup
{
// Bounded nearest-neighbor candidate storage, shared by the map and its contract
// test without pulling in map storage, PCL or ROS. Equal-distance tie selection
// remains the last index, as in the original five-element unrolled comparison.
template <int K, typename Point> class KNNHeap
{
  public:
    static_assert(K > 0 && K <= 255, "KNNHeap count uses uint8_t");
    static constexpr int capacity = K;
    KNNHeap() : count(0), worst_(0), max_dist2_(0.0f) { std::memset(dist2_, 0, sizeof(dist2_)); }
    void reset()
    {
        count = 0; worst_ = 0; max_dist2_ = 0.0f;
        std::memset(dist2_, 0, sizeof(dist2_));
    }
    uint8_t count;
    uint8_t worst_;
    float max_dist2_;
    float dist2_[K];
    std::array<Point, K> points_;
    inline void try_insert(float dist2, const Point &point)
    {
        const bool not_full = count < K;
        if (!not_full && !(dist2 < max_dist2_)) return;
        const uint8_t insert_index = not_full ? count : worst_;
        dist2_[insert_index] = dist2;
        points_[insert_index] = point;
        if (not_full)
        {
            ++count;
            if (dist2 > max_dist2_) { max_dist2_ = dist2; worst_ = insert_index; }
        }
        else
        {
            worst_ = 0;
            max_dist2_ = dist2_[0];
            for (int index = 1; index < K; ++index)
                if (dist2_[index] >= max_dist2_)
                {
                    worst_ = static_cast<uint8_t>(index);
                    max_dist2_ = dist2_[index];
                }
        }
    }
    inline float max_dist2() const { return max_dist2_; }
};
} // namespace LI2Sup
