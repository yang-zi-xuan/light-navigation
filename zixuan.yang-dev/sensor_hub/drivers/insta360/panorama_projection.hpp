#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace panorama {

struct Point {
    float ax, ay, bx, by, weight;
};
struct Map {
    int width, height;
    std::vector<Point> points;
};

namespace detail {
constexpr double pi = 3.14159265358979323846;
struct Axis { double x, y, z; };
struct Pixel { double x, y; bool valid; };

inline double bounded(double value, double low, double high) {
    return std::max(low, std::min(high, value));
}

struct Lens {
    double xi, fx, fy, cx, cy, k1, k2, k3, p1, p2;
    double croll, sroll, cyaw, syaw, cpitch, spitch;
    double calibration_width, calibration_height;
};

inline std::array<Lens, 2> read_v3(const std::string& calibration) {
    std::vector<double> v;
    std::istringstream stream(calibration);
    std::string token;
    while (std::getline(stream, token, '_')) {
        std::size_t end = 0;
        const double x = std::stod(token, &end);
        if (end != token.size() || !std::isfinite(x)) throw std::invalid_argument("Invalid calibration number");
        v.push_back(x);
    }
    if (v.size() != 40 || v.front() != 2 || v.back() < 0 || v.back() > 0xffffffffu ||
        std::floor(v.back()) != v.back() || (static_cast<std::uint32_t>(v.back()) >> 16) != 3)
        throw std::invalid_argument("Expected Insta360 two-lens V3 calibration");
    std::array<Lens, 2> lenses{};
    for (int i = 0; i < 2; ++i) {
        const double* a = v.data() + 1 + 19*i;
        if (a[0] <= 0 || a[1] <= 0 || a[2] <= 0 || a[16] <= 0 || a[17] <= 0)
            throw std::invalid_argument("Invalid V3 lens geometry");
        const double roll = (i ? a[7] : -a[7]) * pi/180.0;
        const double yaw = a[5] * pi/180.0;
        const double pitch = a[6] * pi/180.0;
        lenses[i] = {a[0],a[1],a[2],a[3],a[4],a[11],a[12],a[13],a[14],a[15],
                     std::cos(roll),std::sin(roll),std::cos(yaw),std::sin(yaw),
                     std::cos(pitch),std::sin(pitch),a[16],a[17]};
    }
    return lenses;
}

// Project a unit ray, then map its calibration-canvas pixel through the centred
// sensor crop and scale into the packed preview. Each lens owns half the raster.
inline Pixel project(const Lens& l, Axis ray, int lens, int width, int height,
                     int src_w, int src_h, int dst_w, int dst_h, int offset_x, int offset_y) {
    const double zx = l.cpitch * ray.x + l.spitch * ray.z;
    const double zz = -l.spitch * ray.x + l.cpitch * ray.z;
    const double yy = l.cyaw * ray.y - l.syaw * zz;
    const double z = l.syaw * ray.y + l.cyaw * zz;
    // Rays on the far side cannot be fed through the unified model's second branch.
    if (z < -0.095) return {lens ? width*.75 : width*.25, height*.5, false};
    const double inv = 1.0 / (z + l.xi);
    const double x = (l.croll*zx - l.sroll*yy)*inv;
    const double y = (l.sroll*zx + l.croll*yy)*inv;
    const double r2 = x*x + y*y;
    const double radial = 1 + r2*(l.k1 + r2*(l.k2 + r2*l.k3));
    const double px = l.fx * (x*radial + 2*l.p1*x*y + l.p2*(r2 + 2*x*x)) + l.cx;
    const double py = l.fy * (y*radial + l.p1*(r2 + 2*y*y) + 2*l.p2*x*y) + l.cy;
    const double half = width*.5;
    const double src_x = ((px+.5) * 2/l.calibration_width - lens) * src_w;
    const double src_y = (py+.5) / l.calibration_height * src_h;
    const double u = (src_x - .5*(src_w-dst_w) - offset_x)*half/dst_w - .5;
    const double v = (src_y - .5*(src_h-dst_h) - offset_y)*height/dst_h - .5;
    return {lens*half + bounded(u, 0.0, half-1), bounded(v, 0.0, height-1.0),
            u >= -.5 && u < half-.5 && v >= -.5 && v < height-.5};
}
}  // namespace detail

// Equirectangular longitude runs left to right from -pi to +pi. The centre
// faces the first lens on this mount. A positive optional heading moves the
// centre of the exported panorama to the right around the camera's vertical.
inline Map calibrated_map(const std::string& calibration_v3, int src_w, int src_h,
                          int dst_w, int dst_h, int offset_x, int offset_y, int width, int height,
                          double centre_heading_deg = 0) {
    if (width <= 0 || height <= 0 || width%2 || width/2 != height || !std::isfinite(centre_heading_deg) ||
        src_w < dst_w || src_h < dst_h ||
        dst_w <= 0 || dst_h <= 0)
        throw std::invalid_argument("Expected full dual-fisheye preview and valid crop dimensions");
    const auto lenses = detail::read_v3(calibration_v3);
    Map result{width,height,{}};
    result.points.reserve(static_cast<std::size_t>(width)*height);
    const double overlap = std::sin(3.0*detail::pi/180.0);
    for (int row = 0; row < height; ++row) {
        const double latitude = detail::pi*((row+.5)/height-.5);
        const double down = std::sin(latitude), horizontal = std::cos(latitude);
        for (int col = 0; col < width; ++col) {
            const double longitude = 2*detail::pi*((col+.5)/width-.5) + centre_heading_deg*detail::pi/180;
            const double right = horizontal*std::sin(longitude);
            const double front = horizontal*std::cos(longitude);
            const auto a = detail::project(lenses[0], {right,down,front}, 0, width,height,
                                           src_w,src_h,dst_w,dst_h,offset_x,offset_y);
            const auto b = detail::project(lenses[1], {-right,down,-front}, 1, width,height,
                                           src_w,src_h,dst_w,dst_h,offset_x,offset_y);
            if (!a.valid && !b.valid) throw std::invalid_argument("Lens crops do not cover a full sphere");
            double w = detail::bounded(.5 + .5*front/overlap, 0.0, 1.0);
            w = a.valid ? (b.valid ? w*w*(3-2*w) : 1) : 0;
            result.points.push_back({static_cast<float>(a.x),static_cast<float>(a.y),
                                     static_cast<float>(b.x),static_cast<float>(b.y),static_cast<float>(w)});
        }
    }
    return result;
}
}  // namespace panorama
