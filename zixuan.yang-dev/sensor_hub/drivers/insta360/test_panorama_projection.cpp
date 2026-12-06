#include "panorama_projection.hpp"

#include <iostream>

namespace {
void expect(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

const std::string calibration =
    "2_2_400_400_240_240_0_0_90_0_0_0_0_0_0_0_0_960_480_131"
    "_2_400_400_720_240_0_0_90_0_0_0_0_0_0_0_0_960_480_131_197632";
}

int main() {
    try {
        constexpr int w = 960, h = 480;
        const auto map = panorama::calibrated_map(calibration,480,480,480,480,0,0,w,h);
        auto at = [&map](int col, int row){return map.points.at(row*w+col);};
        expect(map.points.size()==w*h, "All ERP output pixels need a source");
        for (const auto& point : map.points) {
            expect(point.ax>=0 && point.ax<w/2 && point.bx>=w/2 && point.bx<w &&
                   point.ay>=0 && point.ay<h && point.by>=0 && point.by<h &&
                   point.weight>=0 && point.weight<=1, "Invalid source coordinate");
        }
        const auto front = at(w/2,h/2), back = at(0,h/2);
        expect(front.weight==1 && std::abs(front.ax-240)<1 && std::abs(front.ay-240)<1, "Front optical axis");
        expect(back.weight==0 && std::abs(back.bx-720)<1 && std::abs(back.by-240)<1, "Rear optical axis");
        expect(at(w/2,40).ax<front.ax && at(w/2,h-40).ax>front.ax, "Vertical orientation");
        expect(at(3*w/4,h/2).ay<front.ay && at(w/4,h/2).ay>front.ay, "Horizontal orientation");
        const auto seam = at(3*w/4,h/2);
        expect(seam.weight>.4 && seam.weight<.6 && std::abs(seam.by-seam.ay)<2, "Overlap projection");
        expect(std::abs(at(0,h/2).by-at(w-1,h/2).by)<2, "Continuous ERP longitude wrap");
        const auto shifted = panorama::calibrated_map(calibration,480,480,448,448,2,0,w,h);
        expect(shifted.points[h/2*w+w/2].ax<front.ax-1.5, "Sensor window offset");
        const auto rotated = panorama::calibrated_map(calibration,480,480,480,480,0,0,w,h,180);
        expect(rotated.points[h/2*w+w/2].weight==0, "Heading selects the actual opposite lens");
        const auto levelled = panorama::calibrated_map(calibration,480,480,480,480,0,0,w,h,0,{{-1,0,0}});
        const auto below = levelled.points[(h-40)*w+w/2];
        expect(below.ay>front.ay+60 && std::abs(below.ax-front.ax)<2, "Gravity sets nadir on the sphere");
        const auto robot = panorama::calibrated_map(calibration,480,480,480,480,0,0,w,h,180,{{-1,0,0}});
        expect(robot.points[h/2*w+w/2].weight==0, "Levelled robot forward faces lens B");
        for (int column : {w/4,w/2,3*w/4}) {
            const auto reference = levelled.points[h/2*w+(column+w/2)%w];
            const auto sample = robot.points[h/2*w+column];
            expect(std::abs(sample.ax-reference.ax)<1e-3 && std::abs(sample.bx-reference.bx)<1e-3 &&
                   std::abs(sample.ay-reference.ay)<1e-3 && std::abs(sample.by-reference.by)<1e-3,
                   "Mount heading preserves left and right and the levelled horizon");
        }
        const auto vertical = panorama::calibrated_map(calibration,480,480,480,480,0,0,w,h,0,{{0,0,1}});
        expect(vertical.points[(h-1)*w+w/2].weight==1, "Vertical optical axis still covers the sphere");
        for (const auto& bad : {std::string("2_0"), calibration.substr(0,calibration.rfind('_'))+"_131072"}) {
            bool rejected = false;
            try { panorama::calibrated_map(bad,480,480,480,480,0,0,w,h); }
            catch (const std::invalid_argument&) { rejected=true; }
            expect(rejected, "Malformed/unsupported calibration accepted");
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
