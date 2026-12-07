#include "startup_gravity.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
struct Sample { int64_t timestamp; double ax, ay, az, gx, gy, gz; };

std::vector<Sample> packet(int batch, double jitter = .15) {
    std::vector<Sample> out;
    for (int i = 0; i < 50; ++i)
        out.push_back({batch * 100 + 2*i, -1, 0, (i%2 ? jitter : -jitter), 0, 0, 0});
    return out;
}
auto arrival(int batch) {
    return StartupGravity::Clock::time_point{} + std::chrono::milliseconds(100*batch);
}
void expect(bool value, const char* reason) {
    if (!value) throw std::runtime_error(reason);
}
}

int main() {
    try {
        StartupGravity gravity;
        for (int i = 0; i < 10; ++i)
            expect(!gravity.observe(packet(i), arrival(i)), "Accepted before a full second");
        expect(gravity.observe(packet(10), arrival(10)), "Stationary, vibrating mount was rejected");
        expect(gravity.direction()[0] < -.9999, "Incorrect level axis");

        for (int failure = 0; failure < 6; ++failure) {
            StartupGravity estimator;
            for (int i = 0; i < 16; ++i) {
                auto p = packet(i);
                for (auto& s : p) {
                    if (failure == 0) s.gz = .2;             // steady rotation
                    if (failure == 1) s.az *= 2;             // unstable within a packet
                    if (failure == 2) s.ay = (i%2)*.22;      // changing packet direction
                    if (failure == 3) s.timestamp -= i*100;   // replayed timestamps
                }
                if (failure == 4) p[2].ax = std::numeric_limits<double>::quiet_NaN();
                const auto received = arrival(failure == 5 ? 0 : i);
                expect(!estimator.observe(p,received), "Invalid, moving, or buffered samples accepted");
            }
        }
    } catch (const std::exception& err) {
        std::cerr << err.what() << '\n';
        return 1;
    }
}
