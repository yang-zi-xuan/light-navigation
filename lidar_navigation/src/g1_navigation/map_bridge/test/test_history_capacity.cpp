#include "static_obstacle_history.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <sys/resource.h>
#include <unistd.h>

static long rssKiB()
{
    std::ifstream statm("/proc/self/statm");
    long total_pages = 0, resident_pages = 0; statm >> total_pages >> resident_pages;
    return resident_pages * sysconf(_SC_PAGESIZE) / 1024;
}
static void require(bool condition, const char *reason)
{ if (!condition) throw std::runtime_error(reason); }
int main()
{
    try
    {
        const auto process_start_rss = rssKiB();
        g1_navigation::StaticHistoryConfig config; config.max_confirmed_voxels=200000;
        // Promotion is accelerated only for preloading the hard-cap stress
        // state; the default 20-frame/5-second thresholds have separate tests.
        config.promote_frames = 2; config.promote_span_s = 0.1;
        g1_navigation::StaticObstacleHistory history(config);
        const auto empty_rss = rssKiB();
        std::vector<g1_navigation::HistoryRayEvidence> points; points.reserve(50000);
        for (int pass = 0; pass < 2; ++pass)
            for (int batch = 0; batch < 4; ++batch)
            {
                points.clear();
                for (int index = 0; index < 50000; ++index)
                {
                    const int key = batch * 50000 + index;
                    points.push_back({(key % 2200) * 0.1, (key / 2200) * 0.1, 0.2, true});
                }
                history.observe(static_cast<int64_t>((1.0 + pass + batch * 0.1) * 1e9), points);
            }
        require(history.confirmedCount() == config.max_confirmed_voxels, "Stress preload did not fill confirmed capacity");
        const auto full_rss = rssKiB();
        std::size_t high_water = history.size();
        uint64_t rejected = 0;
        for (int frame = 0; frame < 12000; ++frame)
        {
            const double fraction = frame / 11999.0;
            const double world_x = fraction <= 0.5 ? 440.0 * fraction : 440.0 * (1.0 - fraction);
            points.clear();
            // New cells remain inside the local 25 m sensor box, while this
            // synthetic trajectory travels 220 m out and then revisits origin.
            for (int point = 0; point < 16; ++point)
                points.push_back({world_x + point * 0.1, 20.0 + (frame % 20) * 0.1, 0.2, true});
            const auto update = history.observe(10000000000LL + frame * 100000000LL, points);
            require(update.accepted, "Replay source frame was rejected");
            rejected += update.rejected_capacity;
            high_water = std::max(high_water, history.size());
            require(history.size() <= config.max_confirmed_voxels && history.confirmedCount() == config.max_confirmed_voxels,
                    "Replay grew past cap or evicted confirmed static supports");
            if (frame % 3000 == 0)
                std::cout << "frame=" << frame << " source_s=" << 10 + frame * 0.1
                          << " world_x_m=" << world_x << " records=" << history.size()
                          << " confirmed=" << history.confirmedCount()
                          << " rejected=" << rejected << " rss_kib=" << rssKiB() << '\n';
        }
        auto projection = history.projection(0, 0.5, {-1,-1,2,2});
        bool origin_retained = false;
        for (const auto &point : projection)
            if (std::abs(point[0]) < 1e-9 && std::abs(point[1]) < 1e-9) origin_retained = true;
        require(origin_retained && rejected > 0, "220m revisit lost origin history or did not exercise capacity rejection");
        const auto end_rss = rssKiB();
        rusage usage{}; getrusage(RUSAGE_SELF, &usage);
        require(usage.ru_maxrss < 2LL * 1024 * 1024, "Historical state process exceeded 2GiB RSS");
        std::cout << "PASS frames=12000 frequency_hz=10 equivalent_duration_s=1200 max_distance_m=220"
                  << " travel_distance_m=440 high_water_voxels=" << high_water
                  << " confirmed_voxels=" << history.confirmedCount() << " candidate_voxels=0"
                  << " capacity_rejections=" << rejected << " process_start_rss_kib=" << process_start_rss
                  << " empty_history_rss_kib=" << empty_rss << " full_history_rss_kib=" << full_rss
                  << " end_rss_kib=" << end_rss << " peak_rss_kib=" << usage.ru_maxrss
                  << " key_state_payload_bytes=" << history.recordPayloadBytes()
                  << " one_local_projection_payload_bytes=" << projection.size() * sizeof(projection.front()) << '\n';
    }
    catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 1; }
    return 0;
}
