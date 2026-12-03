#include "g1_spatial_memory/lio_surface_support.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <unordered_map>

namespace g1_spatial_memory {
namespace {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
constexpr double tile_size=.16;
constexpr std::size_t max_tiles=8192, max_fits=3072;
constexpr std::int64_t max_age=350000000;
constexpr unsigned block_frames=5;
V vector(Vec3 p) { return V(p.x,p.y,p.z); }

struct Address {
    std::uint64_t key;
    V local;
};
bool bounded(const V& p) { return p.allFinite() && p.cwiseAbs().maxCoeff()<8192.; }
Address address(const V& p) {
    const auto cell=(p/tile_size).array().floor().cast<int>().eval();
    auto code=[](int x){return static_cast<std::uint64_t>(x+65536);};
    return {(code(cell.x())<<34)|(code(cell.y())<<17)|code(cell.z()),
            p-cell.matrix().cast<double>()*tile_size};
}

struct Moments {
    V sum=V::Zero(), low=V::Constant(tile_size), high=V::Zero();
    M products=M::Zero();
    unsigned count{}, frames{}, last_frame{};
    void add(const V& v,unsigned frame) {
        if (last_frame!=frame) { ++frames; last_frame=frame; }
        ++count;
        sum+=v;
        products.noalias()+=v*v.transpose();
        low=low.cwiseMin(v); high=high.cwiseMax(v);
    }
};

struct Reference {
    V center=V::Zero(), normal=V::Zero(), low=V::Zero(), high=V::Zero();
    double sigma{};
    bool valid{};
};
Reference fit(const Moments& a,const Moments& b) {
    Reference result;
    const auto count=a.count+b.count;
    if (count<20 || a.frames+b.frames<3) return result;
    result.center=(a.sum+b.sum)/count;
    const M covariance=(a.products+b.products)/count-result.center*result.center.transpose();
    Eigen::SelfAdjointEigenSolver<M> solve(covariance);
    if (solve.info()!=Eigen::Success) return result;
    const V sig=solve.eigenvalues().cwiseMax(0.).cwiseSqrt();
    if (sig.y()<=.020 || sig.x()>=.0065 || sig.x()>=.20*sig.y()) return result;
    result.sigma=sig.x(); result.normal=solve.eigenvectors().col(0);
    // Fix PCA's arbitrary sign so that a recurrent offset uses the same side after a refit.
    Eigen::Index axis;
    result.normal.cwiseAbs().maxCoeff(&axis);
    if (result.normal[axis]<0.) result.normal=-result.normal;
    result.low=a.low.cwiseMin(b.low); result.high=a.high.cwiseMax(b.high);
    result.valid=true;
    return result;
}

struct Tile {
    Moments previous, current;
    Reference ref;
    std::array<Eigen::Vector3f,12> native;
    std::int64_t native_stamp{};
    unsigned native_count{}, evaluation_frame{};
    bool corroborated{};
    // Per 4 cm subregion and residual sign: two previous frames with unilateral offsets
    // preserve a repeating fine feature. The first band return of a new sign/patch also survives.
    std::array<std::uint64_t,2> seen{}, prior_only{}, recurrent{};

    void prepare(unsigned frame,std::int64_t stamp) {
        if (evaluation_frame==frame) return;
        const bool consecutive=evaluation_frame+1==frame;
        for (int s=0;s<2;++s) {
            const auto unilateral=seen[s]&~seen[1-s];
            recurrent[s]=consecutive ? unilateral&prior_only[s] : 0;
            prior_only[s]=consecutive ? unilateral : 0;
        }
        seen={};
        evaluation_frame=frame;
        corroborated=false;
        if (!ref.valid || native_count==0 || native_count>native.size() ||
            native_stamp>=stamp || stamp-native_stamp>max_age) return;
        double best=tile_size,worst=0.;
        for (unsigned i=0;i<native_count;++i) {
            const double h=std::abs(ref.normal.dot(native[i].cast<double>()-ref.center));
            best=std::min(best,h); worst=std::max(worst,h);
        }
        corroborated=best<=std::max(.0035,1.25*ref.sigma) && worst<=std::max(.008,2.25*ref.sigma);
    }
};
}

struct LioSurfaceSupport::Impl {
    explicit Impl(double r): radius2(r*r) { tiles.reserve(max_tiles); }
    std::unordered_map<std::uint64_t,Tile> tiles;
    std::deque<std::int64_t> confirmed;
    LioSupportStats counters;
    double radius2;
    V base=V::Zero(), anchor=V::Zero();
    std::array<double,4> anchor_q{};
    std::int64_t stamp{}, native_stamp{}, last_native{};
    unsigned frame{};
    void clear() {
        tiles.clear(); confirmed.clear(); frame=0; stamp=native_stamp=last_native=0;
        ++counters.resets;
    }
    void rotate() {
        unsigned fits=0;
        for (auto it=tiles.begin();it!=tiles.end();) {
            auto& tile=it->second;
            if (!tile.current.count && !tile.previous.count) { it=tiles.erase(it); continue; }
            tile.ref.valid=false;
            if (tile.current.count+tile.previous.count>=20) {
                if (fits<max_fits) { tile.ref=fit(tile.previous,tile.current); ++fits; }
                else ++counters.fit_budget_skipped;
            }
            tile.previous=tile.current; tile.current=Moments{}; ++it;
        }
    }
};

LioSurfaceSupport::LioSurfaceSupport(double radius):p_(new Impl(radius)) {}
LioSurfaceSupport::~LioSurfaceSupport()=default;
void LioSurfaceSupport::reset() { p_->clear(); }

void LioSurfaceSupport::begin_frame(std::int64_t stamp,Vec3 base,const std::array<double,4>& q) {
    auto& p=*p_;
    p.base=vector(base);
    double dot=0.;
    for (unsigned i=0;i<4;++i) dot+=q[i]*p.anchor_q[i];
    // Beyond 35 cm or 15 degrees, rebuild support from the new viewpoint. A single
    // 350 ms input gap also invalidates the reference and its earlier native centroids.
    if (p.frame && (stamp<=p.stamp || stamp-p.stamp>max_age || (p.base-p.anchor).squaredNorm()>.35*.35 ||
                    std::abs(dot)<.9914448614)) p.clear();
    if (!p.frame) {p.anchor=p.base; p.anchor_q=q;}
    if (p.frame && p.frame%block_frames==0) p.rotate();
    p.stamp=stamp; ++p.frame;
    if (p.frame%8==0) ++p.counters.complete_frames;
    p.confirmed.push_back(stamp);
    if (p.confirmed.size()>8) p.confirmed.pop_front();
}

bool LioSurfaceSupport::keep(Vec3 point) {
    auto& p=*p_;
    const V v=vector(point);
    if (!p.frame || !bounded(v) || (v-p.base).squaredNorm()>p.radius2) return true;
    const auto a=address(v);
    auto it=p.tiles.find(a.key);
    if (it==p.tiles.end()) {
        if (p.tiles.size()>=max_tiles) {++p.counters.unsupported_tiles; return true;}
        it=p.tiles.try_emplace(a.key).first;
    }
    Tile& tile=it->second;
    tile.current.add(a.local,p.frame); // Learn from all raw returns, including withheld ones.
    if (!tile.ref.valid) return true;
    tile.prepare(p.frame,p.stamp);
    const auto& ref=tile.ref;
    if (!tile.corroborated || (a.local.array()<ref.low.array()-.004).any() ||
        (a.local.array()>ref.high.array()+.004).any()) return true;
    ++p.counters.stable_tests;
    const double signed_h=ref.normal.dot(a.local-ref.center), h=std::abs(signed_h);
    if (h<=std::clamp(ref.sigma,.0025,.006) || h>=std::max(3.5*ref.sigma,.012)) return true;
    const auto sub=(a.local/.04).array().floor().cast<int>().max(0).min(3);
    const auto bit=UINT64_C(1)<<(sub.x()+4*sub.y()+16*sub.z());
    const int side=signed_h>0.;
    const bool first=!(tile.seen[side]&bit) && !(tile.prior_only[side]&bit);
    tile.seen[side]|=bit;
    if (p.frame%8==0 || first || (tile.recurrent[side]&bit)) {
        ++p.counters.sparse_feature_kept;
        return true;
    }
    ++p.counters.suppressed;
    return false;
}

bool LioSurfaceSupport::begin_native(std::int64_t stamp) {
    auto& p=*p_;
    p.native_stamp=0;
    if (stamp<=p.last_native || p.stamp-stamp>max_age ||
        std::find(p.confirmed.begin(),p.confirmed.end(),stamp)==p.confirmed.end()) return false;
    p.native_stamp=p.last_native=stamp;
    ++p.counters.native_frames;
    return true;
}

void LioSurfaceSupport::native_point(Vec3 point) {
    auto& p=*p_;
    const V v=vector(point);
    if (!p.native_stamp || !bounded(v)) return;
    const auto a=address(v);
    const auto it=p.tiles.find(a.key);
    if (it==p.tiles.end()) return;
    auto& tile=it->second;
    if (tile.native_stamp!=p.native_stamp) {
        tile.native_stamp=p.native_stamp; tile.native_count=0;
    }
    if (tile.native_count<tile.native.size()) tile.native[tile.native_count]=a.local.cast<float>();
    ++tile.native_count;
}

LioSupportStats LioSurfaceSupport::stats() const {
    auto out=p_->counters;
    out.tiles=p_->tiles.size();
    for (const auto& kv:p_->tiles) out.stable_tiles+=kv.second.ref.valid;
    return out;
}
}
