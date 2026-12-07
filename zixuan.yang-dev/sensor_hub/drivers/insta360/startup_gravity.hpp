#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

// X4 Air delivers ~50 IMU samples together (500 Hz, device timestamps in ms).
// Average within each packet to remove mount vibration, then require a full
// second of consistent packet directions before defining the panorama horizon.
class StartupGravity {
public:
    using Clock = std::chrono::steady_clock;
    using Vec = std::array<double, 3>;

    template<class Packet>
    bool observe(const Packet& packet, Clock::time_point received) {
        if (packet.empty()) return false;
        if (last_stamp_ >= 0 && packet.front().timestamp - last_stamp_ > 300) clear_window();
        Vec accel{}, gyro{};
        double squares = 0;
        for (const auto& s : packet) {
            const Vec a{{s.ax,s.ay,s.az}}, g{{s.gx,s.gy,s.gz}};
            const double norm2 = dot(a,a);
            if (s.timestamp <= last_stamp_ || !(norm2 >= .25 && norm2 <= 2.25) || !std::isfinite(dot(g,g))) {
                clear_window();
                last_stamp_ = s.timestamp;
                return false;
            }
            last_stamp_ = s.timestamp;
            squares += norm2;
            for (size_t i=0; i<3; ++i) { accel[i] += a[i]; gyro[i] += g[i]; }
        }
        for (size_t i=0; i<3; ++i) { accel[i] /= packet.size(); gyro[i] /= packet.size(); }
        const double norm2 = dot(accel,accel);
        const double variance = std::max(0.0, squares/packet.size() - norm2);
        // Measured mounted at rest: 0.10–0.12 g RMS vibration, packet gyro
        // vector magnitude <0.006. Reject broader excursions and coherent spin.
        if (!(norm2 >= .8*.8 && norm2 <= 1.2*1.2) || variance > .18*.18 || dot(gyro,gyro) > .05*.05) {
            clear_window();
            return false;
        }
        Vec unit = accel;
        for (double& x : unit) x /= std::sqrt(norm2);
        if (samples_ && dot(unit,first_direction_) < .9986) clear_window();  // ~3 degrees
        if (!samples_) {
            first_direction_ = unit;
            first_stamp_ = packet.front().timestamp;
            began_ = received;
        }
        samples_ += packet.size();
        ++packets_;
        for (size_t i=0; i<3; ++i) total_[i] += accel[i]*packet.size();
        return packets_ >= 3 && samples_ >= 32 && last_stamp_-first_stamp_ >= 1000 &&
               received-began_ >= std::chrono::seconds(1);
    }

    Vec direction() const {
        const double n = std::sqrt(dot(total_,total_));
        return {{total_[0]/n,total_[1]/n,total_[2]/n}};
    }
private:
    static double dot(const Vec& a,const Vec& b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
    void clear_window() { samples_=0; packets_=0; total_={}; }
    Vec total_{}, first_direction_{};
    size_t packets_=0, samples_=0;
    int64_t first_stamp_=0, last_stamp_=-1;
    Clock::time_point began_{};
};
