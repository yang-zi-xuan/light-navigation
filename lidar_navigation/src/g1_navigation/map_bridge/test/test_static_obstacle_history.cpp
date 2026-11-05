#include "static_obstacle_history.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>

using g1_navigation::HistoryRayEvidence;
using g1_navigation::StaticHistoryConfig;
using g1_navigation::StaticObstacleHistory;
static void require(bool value, const char *reason)
{ if (!value) throw std::runtime_error(reason); }
static int64_t stamp(double seconds) { return static_cast<int64_t>(seconds * 1e9); }
static StaticHistoryConfig smallConfig()
{
    StaticHistoryConfig config;
    config.promote_frames = 3; config.promote_span_s = 1;
    config.clear_frames = 3; config.clear_span_s = 1; config.free_max_gap_s = 0.6;
    config.candidate_ttl_s = 4; config.max_confirmed_voxels = 100; config.max_candidates = 100; config.sweep_quota = 10;
    return config;
}
static void confirm(StaticObstacleHistory &history, const std::vector<HistoryRayEvidence> &points)
{
    for (double time : {1.0, 1.5, 2.0}) require(history.observe(stamp(time), points).accepted, "hit rejected");
}
int main()
{
    try
    {
        StaticHistoryConfig defaults;
        require(defaults.promote_frames == 20 && defaults.promote_span_s == 5 &&
                defaults.clear_frames == 8 && defaults.clear_span_s == 2 &&
                defaults.free_max_gap_s == 0.5, "Default history thresholds changed");
        auto config = smallConfig();
        StaticObstacleHistory history(config);
        std::vector<HistoryRayEvidence> duplicate(100, {0.3, -0.3, 0.2, true});
        require(history.observe(stamp(1), duplicate).accepted, "First frame rejected");
        require(!history.observe(stamp(1), duplicate).accepted, "Duplicate scan counted");
        require(history.confirmedCount() == 0, "Duplicate rays promoted static cell");
        history.observe(stamp(2), {}); // A missing observation does not reset hit accumulation.
        history.observe(stamp(3), {{static_cast<float>(0.3), static_cast<float>(-0.3), 0.2, true}});
        history.observe(stamp(4), duplicate);
        require(history.confirmedCount() == 1 && history.size() == 1, "Sparse wall hits did not accumulate");
        history.observe(stamp(100), {});
        require(history.confirmedCount() == 1, "FOV/occlusion/absence aged out confirmed wall");
        require(history.projection(-0.5, 0.5, {-10,-10,10,10}).size() == 1 && history.projection(1, 2, {-10,-10,10,10}).empty(),
                "Absolute height projection did not follow current reference band");
        for (double time : {101.0, 101.5, 102.0}) history.observe(stamp(time), {{0.3, -0.3, 1.2, false}});
        require(history.confirmedCount() == 1, "Free at another height removed wall");
        for (double time : {103.0, 104.0, 105.0}) history.observe(stamp(time), {{0.3, -0.3, 0.2, false}});
        require(history.confirmedCount() == 1, "Interrupted free evidence removed wall");
        history.observe(stamp(105.5), {{0.3, -0.3, 0.2, false}, {0.3, -0.3, 0.2, true}});
        require(history.confirmedCount() == 1, "Same-frame free beat hit");
        for (double time : {106.0, 106.5, 107.0}) history.observe(stamp(time), {{0.3, -0.3, 0.2, false}});
        require(history.confirmedCount() == 0 && history.projection(-1, 1, {-10,-10,10,10}).empty(), "Persistent actual free did not clear support");

        StaticObstacleHistory wall(config);
        confirm(wall, {{1, 2, 0.2, true}, {1, 2, 0.4, true}});
        for (double time : {3.0, 3.5, 4.0}) wall.observe(stamp(time), {{1, 2, 0.2, false}});
        require(wall.confirmedCount() == 1 && wall.projection(-1, 1, {-10,-10,10,10}).size() == 1,
                "One cleared height deleted whole wall column");
        for(double time:{5.0,5.5})wall.observe(stamp(time),{{1,2,.4,false}});
        wall.observe(stamp(6),{{1,2,.4,false},{1,2,.4,true,false}});
        require(wall.confirmedCount()==1,"Unqualified real hit lost priority over same-scan free");
        StaticObstacleHistory unqualified(config);
        for(double time:{1.0,1.5,2.0})unqualified.observe(stamp(time),{{1,2,-2,true,false}});
        require(unqualified.candidateCount()==0&&unqualified.confirmedCount()==0,
                "Unqualified capture accumulated candidate evidence");
        StaticObstacleHistory moving(config);
        for (int frame = 0; frame < 10; ++frame)
            moving.observe(stamp(1 + frame * 0.2), {{frame * 0.2, 0, 0, true}});
        require(moving.confirmedCount() == 0, "Brief moving object was promoted");
        StaticObstacleHistory restarted(config);
        require(restarted.size() == 0 && restarted.revision() == 0, "Restart did not clear history");

        config.max_confirmed_voxels = 2; config.max_candidates = 2; config.sweep_quota = 1;
        StaticObstacleHistory capacity(config);
        confirm(capacity, {{1, 1, 0, true}, {2, 2, 0, true}});
        const auto full = capacity.observe(stamp(3), {{3, 3, 0, true}});
        require(full.rejected_capacity == 1 && capacity.confirmedCount() == 2 && capacity.size() == 2,
                "Capacity evicted confirmed walls");
        StaticObstacleHistory cleanup(config);
        cleanup.observe(stamp(1), {{1, 1, 0, true}, {2, 2, 0, true}});
        cleanup.observe(stamp(10), {});
        require(cleanup.size() == 1, "Candidate sweep exceeded quota");
        cleanup.observe(stamp(11), {});
        require(cleanup.size() == 0, "Candidate sweep did not reclaim expired record");
        require(!cleanup.observe(stamp(10), {}).accepted, "Out-of-order evidence accepted");
        config.max_frame_points = 1;
        StaticObstacleHistory bounded(config);
        require(!bounded.observe(stamp(1), {{1, 1, 0, true}, {2, 2, 0, true}}).accepted && bounded.size() == 0,
                "Oversized evidence frame mutated history");

        // Routine regression uses 200k records. The separate accelerated stress
        // program fills the production ten-million confirmed capacity.
        config = defaults; config.promote_frames = 2; config.promote_span_s = 0.1;
        StaticObstacleHistory load(config);
        std::vector<HistoryRayEvidence> points; points.reserve(50000);
        auto start = std::chrono::steady_clock::now();
        for (int pass = 0; pass < 2; ++pass)
            for (int batch = 0; batch < 4; ++batch)
            {
                points.clear();
                for (int i = 0; i < 50000; ++i) points.push_back({(batch * 50000 + i) * 0.1, 0, 0.2, true});
                load.observe(stamp(1 + pass + batch * 0.1), points);
            }
        require(load.size() == 200000 && load.confirmedCount() == 200000, "Capacity load did not confirm all supports");
        require(load.projection(0, 0.5, {19900,-1,20000,1}).size() == 1000, "Local range query dropped remote history");
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        std::cout << "Static history evidence, height, visibility, restart, bounded sweep/capacity passed; "
                  << "payload_bytes=" << StaticObstacleHistory::recordPayloadBytes()
                  << " records=" << load.size() << " 8_frames_plus_projection_ms=" << ms << '\n';
    }
    catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 1; }
    return 0;
}
