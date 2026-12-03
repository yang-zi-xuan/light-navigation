#include "g1_spatial_memory/visibility.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace g1_spatial_memory {
namespace {
bool finite(Vec3 p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
double squared(double x) { return x*x; }

bool on_body_ray(Vec3 p, const BodySphere &sphere, double margin) {
    const double d2 = squared(p.x) + squared(p.y) + squared(p.z);
    if (d2 == 0) return false;
    const Vec3 c = sphere.center;
    const double fraction = std::clamp((p.x*c.x + p.y*c.y + p.z*c.z)/d2, 0.0, 1.0);
    return squared(p.x*fraction-c.x) + squared(p.y*fraction-c.y) +
           squared(p.z*fraction-c.z) <= squared(sphere.radius_m + margin);
}
}  // namespace

bool RegisteredBodyMask::contains(Vec3 p) const {
    if (!valid || !finite(p)) return false;
    return std::any_of(spheres.begin(), spheres.end(), [p](const BodySphere &s) {
        return squared(p.x-s.center.x) + squared(p.y-s.center.y) + squared(p.z-s.center.z)
            <= squared(s.radius_m);
    });
}

bool DepthView::valid() const {
    const auto item = format == DepthFormat::U16 ? 2u : 4u;
    return bytes && width >= 3 && width <= 4096 && height >= 3 && height <= 4096 &&
           stride >= width*item && static_cast<std::uint64_t>(height)*stride == size &&
           size <= 16u*1024u*1024u && std::isfinite(scale_m) && scale_m > 0 &&
           (format != DepthFormat::Float32 || scale_m == 1.0) &&
           std::isfinite(fx) && fx > 0 && std::isfinite(fy) && fy > 0 &&
           cx >= 0 && cx < width && cy >= 0 && cy < height;
}

double DepthView::metres(std::uint32_t x, std::uint32_t y) const {
    // The caller validates the layout once per image and checks x/y before calling.
    const auto len = format == DepthFormat::U16 ? 2u : 4u;
    const auto *ptr = bytes + static_cast<std::size_t>(y)*stride + x*len;
    std::uint32_t bits = 0;
    for (unsigned i = 0; i < len; ++i) {
        const unsigned shift = 8u*(big_endian ? len-i-1u : i);
        bits |= static_cast<std::uint32_t>(ptr[i]) << shift;
    }
    if (format == DepthFormat::U16) return bits*scale_m;
    float result;
    static_assert(sizeof(result) == sizeof(bits), "float32 depth requires 4-byte float");
    std::memcpy(&result, &bits, sizeof(result));
    return result;
}

bool DepthLimits::valid() const {
    return std::isfinite(near_m) && near_m > 0 && std::isfinite(far_m) && far_m > near_m &&
           std::isfinite(axial_tolerance_m) && axial_tolerance_m > 0 &&
           std::isfinite(max_patch_span_m) && max_patch_span_m >= 0 &&
           std::isfinite(lateral_error_m) && lateral_error_m >= 0 &&
           std::isfinite(coverage_m) && coverage_m > lateral_error_m;
}

DepthVisibility::DepthVisibility(DepthView image, DepthLimits limits, RegisteredBodyMask body)
: image_(image), limits_(limits), body_(std::move(body)) {
    ready_ = image_.valid() && limits_.valid() && body_.configured && body_.valid &&
             !body_.spheres.empty() && body_.spheres.size() <= 128 &&
             std::all_of(body_.spheres.begin(),body_.spheres.end(),[](const BodySphere &s) {
                 return finite(s.center) && std::isfinite(s.radius_m) && s.radius_m > 0;
             });
}

Evidence DepthVisibility::classify(Vec3 p) const {
    if (!ready_ || !finite(p) || p.z < limits_.near_m || p.z > limits_.far_m)
        return Evidence::Unknown;
    const double u = image_.fx*(p.x/p.z) + image_.cx;
    const double v = image_.fy*(p.y/p.z) + image_.cy;
    if (!(u >= .5 && v >= .5 && u < image_.width-1.5 && v < image_.height-1.5))
        return Evidence::Unknown;
    const auto x = static_cast<int>(std::floor(u+.5));
    const auto y = static_cast<int>(std::floor(v+.5));
    const double offset = p.z * std::hypot((u-x)/image_.fx,(v-y)/image_.fy);
    if (offset + limits_.lateral_error_m > limits_.coverage_m) return Evidence::Unknown;
    for (const auto &sphere : body_.spheres)
        if (on_body_ray(p,sphere,limits_.coverage_m)) return Evidence::Occluded;

    // Every pixel in the 3x3 neighbourhood must be valid and on a compatible surface.
    // A nearer return or a hole vetoes any pass-through inferred from the centre pixel.
    double min_z = std::numeric_limits<double>::infinity(), max_z = 0;
    for (int row = y-1; row <= y+1; ++row) {
        for (int col = x-1; col <= x+1; ++col) {
            const double z = image_.metres(col,row);
            if (!std::isfinite(z) || z < limits_.near_m || z > limits_.far_m)
                return Evidence::Unknown;
            min_z = std::min(min_z,z);
            max_z = std::max(max_z,z);
        }
    }
    const double tol = limits_.axial_tolerance_m;
    if (max_z < p.z-tol) return Evidence::Occluded;
    if (max_z-min_z > limits_.max_patch_span_m) return Evidence::Unknown;
    if (min_z > p.z+tol) {
        // A return coinciding with the robot, or lying beyond its predicted silhouette, cannot
        // qualify as independent scene evidence even if the old point was in front of the robot.
        const double reach=(max_z+tol)/p.z;
        const Vec3 measured_ray{p.x*reach,p.y*reach,p.z*reach};
        for (const auto &sphere : body_.spheres)
            if (on_body_ray(measured_ray,sphere,limits_.coverage_m)) return Evidence::Unknown;
        return Evidence::Passes;
    }
    if (min_z >= p.z-tol && max_z <= p.z+tol) return Evidence::Hit;
    return Evidence::Unknown;
}
}  // namespace g1_spatial_memory
