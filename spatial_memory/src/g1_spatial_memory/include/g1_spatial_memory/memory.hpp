#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <memory>
#include <optional>
#include <vector>

namespace g1_spatial_memory {

struct Vec3 { double x{}, y{}, z{}; };  // metres, map frame
struct PointId { std::uint64_t session{}, value{}; };
enum class Evidence : std::uint8_t { Unknown, Hit, Occluded, Passes };
enum class EndReason : std::uint8_t { Cleared, OutsideTimeout, CapacityReplaced, OutsideHeight };
struct PointView {
    PointId id;
    Vec3 position;
    std::int64_t first_ns{}, last_direct_ns{};
    std::uint32_t surface{};  // 0 means association unavailable
    std::uint16_t support_frames{};
    Evidence visibility{Evidence::Unknown};
    std::int64_t evidence_ns{};  // last qualified visibility observation
};
struct Event {
    PointId id;
    EndReason reason{};
    std::int64_t stamp_ns{};
};
struct Config {
    std::uint32_t capacity{8388608};
    std::uint32_t bucket_limit{20};
    double radius_m{4.0};
    double height_m{1.8};
    std::int64_t outside_ns{10000000000LL};
    std::int64_t max_pose_gap_ns{350000000LL};
    std::uint32_t history_limit{16384};
    // Once remaining slots fall to this share, prefer the first point in each new cm bucket.
    // Zero disables the reserve for controlled comparisons.
    double coverage_reserve_fraction{0.0};
    // Tests compare full-pool admission with the same map and exact input ordering.
    bool coverage_neighbour_donors{true};
};
struct Stats {
    std::uint32_t points{}, buckets{}, blocks{}, coverage_reserve_slots{};
    std::uint64_t session{}, revision{}, merged{}, bucket_rejected{}, pool_rejected{},
        invalid_rejected{}, range_rejected{}, capacity_replaced{}, cleared{}, forgotten{},
        stale_frames{}, pose_gaps{}, index_rejected{}, coverage_reserve_rejected{}, fixed_bytes{},
        local_detail_replaced{}, new_bucket_replaced{}, measurement_renewed{}, replacement_budget_skipped{}, neighbourhood_probes{}, neighbourhood_replaced{}, weak_detail_requests{}, weak_detail_replaced{}, far_replaced{}, stale_cell_replaced{}, height_clipped{};
    std::int64_t pose_ns{}, frame_ns{};
};
struct Region {
    std::vector<PointView> points;
    bool truncated{};
};

// Single-writer object. Serialize queries with updates. Times are source ROS nanoseconds.
// The adapter must explicitly reset on a confirmed change of localization session.
class Memory {
public:
    explicit Memory(Config config = {});
    ~Memory();
    Memory(const Memory&) = delete;
    Memory& operator=(const Memory&) = delete;

    void reset();
    // Install map = R * anchor + t before any pose or historical slot is admitted.
    // All public spatial queries and live inputs use map. The persistent centimetre grid
    // and the 51-byte seed keep their original anchor coordinates. Reset restores identity.
    // Invalid transforms or a nonempty instance return false and preserve the prior frame.
    bool set_anchor_to_map(const std::array<double,12>& row_major_3x4);
    // Startup-only handoff of a full live slot table. Rebuilds indexes while preserving
    // IDs and evidence times. A bad file throws; dispose of that instance on failure.
    void restore_full_history(std::istream& input, const Stats& prior, std::int64_t cutoff,
                              std::uint32_t expected_crc,
                              std::vector<std::uint32_t>* inherited_generations=nullptr);
    // An explicit invalid-tracking sample interrupts the known trajectory until recovery.
    void interrupt_pose_continuity();
    // Pose inputs are cylinder origins: measured base XY and lower sole Z in gravity-aligned map.
    bool update_pose(std::int64_t stamp_ns, Vec3 base);
    // Requires matching update_pose, strictly increasing stamps. A failed call closes insertion.
    bool begin_frame(std::int64_t stamp_ns, Vec3 base);
    // Admit an increasing, delayed native batch only with its independently confirmed
    // same-session source pose. It cannot move the current pose or replay newer evidence.
    bool begin_lagged_frame(std::int64_t stamp_ns, Vec3 source_base);
    // surface=0 permits only exact-position coalescing. Capacity eviction retires an ID;
    // geometric redundancy never refreshes a neighbour's observation time or identity.
    // Positive tags must name verified compatible rigid surface patches within this session.
    std::optional<PointId> insert(Vec3 point, std::uint32_t surface = 0);
    // One consolidated verdict per ID and source stamp. Hit from insertion dominates that stamp.
    bool observe(PointId id, std::int64_t stamp_ns, Evidence evidence);
    // Adapter-certified free-space cell, backed by >=3 distinct actual scans.
    // The complete run must follow the point's latest evidence and last 0.2..3 s.
    bool observe_confirmed_free(PointId id, std::int64_t first_ns, std::int64_t last_ns,
                                std::uint32_t frame_count);
    std::optional<PointView> locate(PointId id) const;
    // Bounded lookup of actual occupants of one historical centimetre cell.
    std::vector<PointView> cell_points(Vec3 map_position) const;
    // Query actual XYZ within a map-axis-aligned half-open cube, edge (0, 0.04] m.
    // Enumerates centimetre hash keys, independent of total pool population.
    std::vector<PointView> cube_points(Vec3 map_center, double edge_m) const;
    // Circular traversal of the bounded 10 cm spatial directory. A zero cursor
    // begins a fresh directory snapshot; reaching its end restores cursor=0.
    std::vector<Vec3> block_centres(std::uint32_t& cursor, std::uint32_t limit) const;
    Vec3 block_half_extent() const;
    // Map-aligned 10 cm block, occupied 2 cm cells packed at x + 5*y + 25*z.
    // Empty blocks return zeros. A transformed historical grid returns nullopt.
    std::optional<std::array<std::uint64_t,2>> occupied_mask(int block_x,int block_y,int block_z) const;
    // Interleave slot ages when looking for stale surfaces throughout a large pool.
    std::vector<PointView> visibility_sample(std::uint32_t& cursor,std::uint32_t work) const;
    Region region(Vec3 center, Vec3 half_extent, std::size_t limit = 256) const;
    std::vector<Event> history(PointId id, std::size_t limit = 32) const;
    // Circular scan over allocated slot IDs, bounded by work, useful for visibility tests.
    std::vector<PointView> sample(std::uint32_t& cursor, std::uint32_t work) const;
    // Display snapshot only. Sample occupied blocks and the full span of allocated slots.
    static constexpr std::uint32_t overview_limit = 131072;
    std::vector<Vec3> overview(std::uint32_t limit) const;
    // Each fixed slot belongs to exactly one chunk. Deleted slots are skipped. A
    // caller replaying several chunks must track the session and revision of each read.
    static constexpr std::uint32_t chunk_slots = 65536;
    static constexpr std::uint32_t chunk_count = 128;
    std::uint32_t allocated_slots() const;
    bool read_chunk(std::uint32_t chunk, std::vector<float>& xyz,
                    std::vector<std::uint16_t>* offsets=nullptr) const;
    std::uint64_t delta_head() const;
    // Read unique slots touched in (after,next]. Return their latest absolute values.
    // Clients retry from a full chunk baseline if overwritten mutations make a gap.
    const char* read_delta(std::uint64_t after, std::uint32_t limit, std::uint64_t& next,
                           std::vector<std::uint32_t>& slots, std::vector<float>& xyz) const;
    const std::array<std::uint64_t, chunk_count>& chunk_revisions() const;
    const std::array<std::uint64_t, chunk_count>& chunk_removal_revisions() const;
    Stats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace g1_spatial_memory
