#include "g1_spatial_memory/memory.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <istream>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace g1_spatial_memory {
namespace {
constexpr std::uint32_t none = UINT32_MAX;
constexpr std::uint32_t max_points = 8388608;
static_assert(Memory::chunk_slots * Memory::chunk_count == max_points);
constexpr unsigned max_probe = 128;
constexpr double cell_m = 0.01;
constexpr double witness_distance2 = 0.00125 * 0.00125;
constexpr unsigned local_checks_per_frame = 1024;
constexpr unsigned global_checks_per_frame = 8192;
// Independent reservations keep occupied cells from using work intended for first
// coverage of new cells. Both also bound successful erase/relink work per scan.
constexpr unsigned detail_budget=96, new_cell_budget=512;
// Raw return growth must fill every available centimetre cell, including cells
// already containing a first return. Full-cell renewal has a separate budget.
constexpr unsigned growth_budget=8192, full_cell_budget=256;
constexpr int cells_per_block = 10;
constexpr double block_m = cells_per_block * cell_m;
constexpr double half_diagonal = 0.08660254037845;  // sqrt(3) * 0.05, rounded up

bool finite(Vec3 p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
Vec3 sub(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double horizontal2(Vec3 p) {return p.x*p.x+p.y*p.y;}
double norm2(Vec3 p) { return dot(p,p); }
bool equal(Vec3 a, Vec3 b) { return a.x==b.x && a.y==b.y && a.z==b.z; }

using Matrix34 = std::array<double,12>;
constexpr Matrix34 identity34{1,0,0,0, 0,1,0,0, 0,0,1,0};

Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}

// The centroid/return pools, retention blocks and every historic ID stay in anchor.
// Precompute the true inverse of the accepted numeric rotation so a serialized matrix
// with rounded coefficients also has a conservative inverse query bounding box.
struct AnchorFrame {
    Matrix34 forward{identity34};
    std::array<Vec3,3> inverse_rows{};
    bool active{};

    bool set(const Matrix34& a) {
        for (const auto v:a) if (!std::isfinite(v)) return false;
        const Vec3 x{a[0],a[1],a[2]}, y{a[4],a[5],a[6]}, z{a[8],a[9],a[10]};
        constexpr double tolerance=1e-6;
        const double determinant=dot(x,cross(y,z));
        if (!(std::abs(dot(x,x)-1)<=tolerance && std::abs(dot(y,y)-1)<=tolerance &&
              std::abs(dot(z,z)-1)<=tolerance && std::abs(dot(x,y))<=tolerance &&
              std::abs(dot(x,z))<=tolerance && std::abs(dot(y,z))<=tolerance &&
              std::abs(determinant-1)<=tolerance)) return false;
        const Vec3 u=cross(y,z), v=cross(z,x), w=cross(x,y);
        inverse_rows={Vec3{u.x/determinant,v.x/determinant,w.x/determinant},
                      Vec3{u.y/determinant,v.y/determinant,w.y/determinant},
                      Vec3{u.z/determinant,v.z/determinant,w.z/determinant}};
        forward=a;
        active=a!=identity34;
        return true;
    }

    Vec3 to_map(Vec3 p) const {
        if (!active) return p;
        const auto& a=forward;
        return {a[0]*p.x+a[1]*p.y+a[2]*p.z+a[3],
                a[4]*p.x+a[5]*p.y+a[6]*p.z+a[7],
                a[8]*p.x+a[9]*p.y+a[10]*p.z+a[11]};
    }

    Vec3 to_anchor(Vec3 p) const {
        if (!active) return p;
        const Vec3 d{p.x-forward[3],p.y-forward[7],p.z-forward[11]};
        return {dot(inverse_rows[0],d),dot(inverse_rows[1],d),dot(inverse_rows[2],d)};
    }

    double roundoff(Vec3 p) const {
        return 16*std::numeric_limits<double>::epsilon() *
            std::max({1.,std::abs(p.x),std::abs(p.y),std::abs(p.z),
                     std::abs(forward[3]),std::abs(forward[7]),std::abs(forward[11])});
    }
    Vec3 measurement_to_anchor(Vec3 p) const {
        if (!active || !finite(p)) return p;
        const auto a=to_anchor(p);
        // Float rounding normally absorbs the rigid transform's arithmetic error, except
        // at zero. Preserve zero-plane membership and exact inherited IDs there too.
        const auto e=roundoff(p);
        if (std::abs(a.x)>e && std::abs(a.y)>e && std::abs(a.z)>e) return a;
        const Vec3 rounded{std::abs(a.x)<=e?0.:static_cast<float>(a.x),
                           std::abs(a.y)<=e?0.:static_cast<float>(a.y),
                           std::abs(a.z)<=e?0.:static_cast<float>(a.z)};
        return equal(to_map(rounded),p)?rounded:a;
    }

    Vec3 extent_to_anchor(Vec3 half, Vec3 center) const {
        if (!active) return half;
        // Enclose all eight corners. Padding affects only block selection. The final
        // comparison uses the original map-space box and the actual transformed return.
        const double pad=roundoff(center)+roundoff(half);
        auto extent=[&](Vec3 row) {
            return std::abs(row.x)*half.x+std::abs(row.y)*half.y+std::abs(row.z)*half.z+pad;
        };
        return {extent(inverse_rows[0]),extent(inverse_rows[1]),extent(inverse_rows[2])};
    }
};

struct Key {
    std::int32_t x{}, y{}, z{};
    bool operator==(const Key& o) const { return x==o.x && y==o.y && z==o.z; }
};
struct Hash {
    std::size_t operator()(const Key& key) const noexcept {
        // Incorporate all signed coordinates; hash collisions still compare full keys.
        auto mix = [](std::uint64_t v) {
            v ^= v >> 30; v *= UINT64_C(0xbf58476d1ce4e5b9);
            v ^= v >> 27; v *= UINT64_C(0x94d049bb133111eb);
            return v ^ (v >> 31);
        };
        const auto xy=(std::uint64_t(static_cast<std::uint32_t>(key.x))<<32) |
                      static_cast<std::uint32_t>(key.y);
        return mix(mix(xy)+UINT64_C(0x9e3779b97f4a7c15)*static_cast<std::uint32_t>(key.z));
    }
};
bool valid_position(Vec3 p) {
    constexpr double limit = 8192.0;  // keep binary32 XYZ spacing below 1 mm in this map frame
    return finite(p) && std::abs(p.x)<limit && std::abs(p.y)<limit && std::abs(p.z)<limit;
}
Key cm_key(Vec3 p) {
    return {static_cast<int>(std::floor(p.x*100)),static_cast<int>(std::floor(p.y*100)),
            static_cast<int>(std::floor(p.z*100))};
}
Key detail_key(Vec3 p) {
    return {static_cast<int>(std::floor(p.x*400)),static_cast<int>(std::floor(p.y*400)),
            static_cast<int>(std::floor(p.z*400))};
}
int floor_block(int v) { return v/cells_per_block - (v%cells_per_block < 0); }
Key block_key(Key k) { return {floor_block(k.x),floor_block(k.y),floor_block(k.z)}; }

unsigned subcell_index(Key cm,Key block) {
    const auto x=(cm.x-10*block.x)/2, y=(cm.y-10*block.y)/2, z=(cm.z-10*block.z)/2;
    return static_cast<unsigned>(x+5*y+25*z);
}

struct Slot {
    std::int64_t first{}, direct{}, evidence{}, timer{};
    // Pass runs are only meaningful inside the active radius. Outside slots use
    // the same word for the start of their uninterrupted range-expiry interval.
    std::int64_t outside() const {return votes ? 0 : timer;}
    void set_outside(std::int64_t t) {
        if(t) {votes=0;timer=t;}
        else if(!votes) timer=0;
    }
    void cancel_pass() {if(votes) {votes=0;timer=0;}}
    float x{}, y{}, z{};
    std::uint32_t surface{}, next{none};
    std::uint16_t supports{};
    std::uint8_t votes{};
    Evidence visibility{Evidence::Unknown};
    Vec3 xyz() const { return {x,y,z}; }
};
struct Links { std::uint32_t next{none}, prev{none}, generation{1}; };
// A bucket's head already owns its exact centimetre key. Packing the index and
// population avoids a duplicate XYZ key per hash entry (16 million entries).
struct Bucket {
    std::uint32_t head:24, count:8;
    std::uint32_t first() const {return count ? head : none;}
};
struct Block {
    std::array<std::uint64_t,2> occupied{};
    void mark_subcell(unsigned n) {occupied[n/64]|=std::uint64_t{1}<<(n%64);}
    std::uint32_t head{none};
    bool inside{true}, outside{false}, certified{};
    Vec3 checked_origin{};
    double radial_margin{}, max_inside_r2{};
    // A new slot is inside the current circle. Shrink the previous proof if
    // its radius about the proof origin is larger than the previous maximum.
    void admit_xy(Vec3 p,double radius) {
        if(!certified) return;
        const double r2=horizontal2(sub(p,checked_origin));
        if(r2>max_inside_r2) {
            max_inside_r2=r2;
            radial_margin=std::min(radial_margin,radius-std::sqrt(r2));
            if(radial_margin<0) certified=false;
        }
    }
    double min_z{std::numeric_limits<double>::infinity()}, max_z{-std::numeric_limits<double>::infinity()};
    void include_z(double z) {min_z=std::min(min_z,z);max_z=std::max(max_z,z);}
    std::int64_t earliest{};  // oldest active outside_since when whole block is outside
};
static_assert(sizeof(Slot)==56 && sizeof(Links)<=16 && sizeof(Bucket)==4,
              "Budgeted point memory layout exceeded");
std::uint64_t new_session() {
    static std::atomic<std::uint64_t> seq{[] {
        std::random_device rng;
        return (std::uint64_t(rng()) << 32) | static_cast<std::uint64_t>(rng()) | 1;
    }()};
    return seq.fetch_add(1);
}
}  // namespace

struct Memory::Impl {
    explicit Impl(Config config): cfg(config) {
        if (!cfg.capacity || cfg.capacity>max_points || !cfg.bucket_limit || cfg.bucket_limit>20 ||
            !std::isfinite(cfg.radius_m) || cfg.radius_m<=0 || cfg.radius_m>4.0 ||
            !std::isfinite(cfg.height_m) || cfg.height_m<=0 || cfg.height_m>1.8 ||
            cfg.outside_ns<=0 || cfg.max_pose_gap_ns<=0 || cfg.history_limit>65536 ||
            !std::isfinite(cfg.coverage_reserve_fraction) || cfg.coverage_reserve_fraction<0 ||
            cfg.coverage_reserve_fraction>1)
            throw std::invalid_argument("invalid spatial memory config");
        std::size_t cells=2;
        while (cells<2ULL*cfg.capacity) cells*=2;
        table.resize(cells);
        slots.reserve(cfg.capacity); links.reserve(cfg.capacity);
        block_limit=131072;
        blocks.reserve(std::min(block_limit,cfg.capacity));
        events.resize(cfg.history_limit);
        donors.resize(std::min<std::uint32_t>(8192,cfg.capacity));
        changed_slots.resize(std::min<std::uint32_t>(2097152,std::max<std::uint32_t>(256,cfg.capacity)));
        counts.session=new_session();
        counts.coverage_reserve_slots=static_cast<std::uint32_t>(cfg.capacity*cfg.coverage_reserve_fraction);
        counts.fixed_bytes=cells*sizeof(Bucket)+std::uint64_t(cfg.capacity)*(sizeof(Slot)+sizeof(Links))+
            events.size()*sizeof(Event)+donors.size()*sizeof(PointId)+changed_slots.size()*sizeof(std::uint32_t);
    }

    Config cfg;
    AnchorFrame anchor;
    std::vector<Bucket> table;
    std::vector<Slot> slots;
    std::vector<Links> links;
    std::unordered_map<Key,Block,Hash> blocks;
    mutable std::vector<Key> query_blocks;
    std::array<std::uint64_t,Memory::chunk_count> chunk_versions{}, removal_versions{};
    std::vector<std::uint32_t> changed_slots;
    std::uint64_t delta_head{};
    void mark_geometry(std::uint32_t slot) {
        changed_slots[delta_head % changed_slots.size()] = slot;
        ++delta_head;
    }
    std::uint32_t block_limit{}, free_head{none};
    std::vector<Event> events;
    std::size_t event_next{}, event_count{};
    std::vector<PointId> donors;
    std::size_t donor_first{}, donor_count{};
    std::uint32_t donor_cursor{}, local_cursor{};
    unsigned local_checks{}, global_checks{}, nomination_checks{}, renewal_checks{};
    std::uint32_t nomination_cursor{}, neighbourhood_cursor{};
    unsigned neighbourhood_work{},weak_work{},frame_sequence{};
    // Rebuild only the block ordering under pressure. Work within its linked lists
    // resumes across requests, including when the farthest block is freshly hit.
    std::vector<std::pair<double,Key>> far_blocks;
    std::int64_t far_order_ns{};
    std::size_t far_block{};
    std::uint32_t far_slot{none};
    unsigned far_work{}, novelty_admissions{};
    unsigned peer_probes{}, peer_cursor{};
    struct AdmissionBudget {
        unsigned previous_requests{}, requests{}, spent{}, phase{};
        void begin(unsigned sequence) {
            previous_requests=requests;requests=spent=0;
            phase=previous_requests ? (sequence*2654435761U)%previous_requests : 0;
        }
        bool consider(unsigned limit) {
            ++requests;
            if(spent>=limit) return false;
            // Use the preceding scan's pressure to spread offers over scan order.
            // Exact hits remain eligible independently of this replacement budget.
            if(previous_requests<=limit) return true;
            phase+=limit;
            if(phase<previous_requests) return false;
            phase-=previous_requests;
            return true;
        }
    };
    AdmissionBudget details,new_cells,growth,refresh;
    Stats counts;
    Vec3 base{}, frame_base{};
    std::int64_t continuity_start{}, last_clear{};

    void open_frame(std::int64_t stamp,Vec3 source_base) {
        local_checks=global_checks=nomination_checks=renewal_checks=0;
        far_work=novelty_admissions=0;
        peer_probes=0;
        neighbourhood_work=weak_work=0;++frame_sequence;
        details.begin(frame_sequence);new_cells.begin(frame_sequence);
        growth.begin(frame_sequence);refresh.begin(frame_sequence);
        far_block=0;far_slot=none;
        frame_base=source_base; counts.frame_ns=stamp; frame_open=true;
    }
    bool frame_open{}, interrupted{};

    PointId id(std::uint32_t pos) const {
        return {counts.session,(std::uint64_t(links[pos].generation)<<32)|pos};
    }
    bool valid(PointId ref) const {
        auto i=static_cast<std::uint32_t>(ref.value);
        return ref.session==counts.session && i<slots.size() && slots[i].first &&
               links[i].generation == ref.value>>32;
    }
    std::uint32_t bucket(Key k) const {
        const auto mask=table.size()-1;
        auto pos=Hash{}(k)&mask;
        for (unsigned step=0;step<max_probe;++step,pos=(pos+1)&mask)
            if (!table[pos].count || cm_key(slots[table[pos].head].xyz())==k) return static_cast<std::uint32_t>(pos);
        return none;
    }
    void erase_bucket(std::uint32_t hole) {
        // Back-shift a linear-probe cluster to avoid accumulating tombstones.
        const auto mask=static_cast<std::uint32_t>(table.size()-1);
        for (auto pos=(hole+1)&mask;table[pos].count;pos=(pos+1)&mask) {
            const auto home=static_cast<std::uint32_t>(Hash{}(cm_key(slots[table[pos].head].xyz())))&mask;
            if (((pos-home)&mask) > ((hole-home)&mask)) {
                table[hole]=table[pos]; hole=pos;
            }
        }
        table[hole]=Bucket{};
        --counts.buckets;
    }
    PointView view(std::uint32_t i, Vec3 map_position) const {
        const Slot& s=slots[i];
        return {id(i),map_position,s.first,s.direct,s.surface,s.supports,s.visibility,s.evidence};
    }
    PointView view(std::uint32_t i) const {
        return view(i,anchor.to_map(slots[i].xyz()));
    }
    void record(PointId ref,EndReason why,std::int64_t t) {
        if (events.empty()) return;
        events[event_next]={ref,why,t};
        event_next=(event_next+1)%events.size();
        event_count=std::min(event_count+1,events.size());
    }
    // Callers walking the block map remove its empty entries after traversal.
    void erase(std::uint32_t i,EndReason why,std::int64_t stamp,bool prune_block) {
        auto& s=slots[i];
        const auto key=cm_key(s.xyz());
        auto bidx=bucket(key);
        auto& b=table[bidx];
        if (b.head==i) {
            if (s.next!=none) b.head=s.next;
        } else {
            auto prev=b.head;
            while (slots[prev].next!=i) prev=slots[prev].next;
            slots[prev].next=s.next;
        }
        const auto coarse=block_key(key);
        auto bit=blocks.find(coarse);
        if (--b.count==0) {
            erase_bucket(bidx);
            const auto subcell=subcell_index(key,coarse);
            // A 2 cm region can still contain up to seven neighbouring cm buckets.
            // Recheck only when the final point of a constituent bucket leaves.
            const Key lo{key.x-(key.x-10*coarse.x)%2,key.y-(key.y-10*coarse.y)%2,
                         key.z-(key.z-10*coarse.z)%2};
            bool populated=false;
            for(int n=0;n<8 && !populated;++n) {
                const Key other{lo.x+(n&1),lo.y+((n>>1)&1),lo.z+(n>>2)};
                if(other==key) continue;
                const auto index=bucket(other);
                populated=index!=none && table[index].count;
            }
            if(!populated) bit->second.occupied[subcell/64]&=~(std::uint64_t{1}<<(subcell%64));
        }
        auto& l=links[i];
        if (l.prev==none) bit->second.head=l.next;
        else links[l.prev].next=l.next;
        if (l.next!=none) links[l.next].prev=l.prev;
        if (prune_block && bit->second.head==none) blocks.erase(bit);
        record(id(i),why,stamp);
        switch (why) {
            case EndReason::Cleared: ++counts.cleared; last_clear=std::max(last_clear,stamp); break;
            case EndReason::OutsideHeight: ++counts.height_clipped; break;
            case EndReason::OutsideTimeout: ++counts.forgotten; break;
            case EndReason::CapacityReplaced: ++counts.capacity_replaced; break;
        }
        s.first=0;
        // Exhausted generations retire a slot for the remainder of the session.
        if (++l.generation!=0) {s.next=free_head; free_head=i;}
        --counts.points;
        const auto version=++counts.revision;
        chunk_versions[i/Memory::chunk_slots]=version;
        mark_geometry(i);
        removal_versions[i/Memory::chunk_slots]=version;
    }
    void hint_donor(std::uint32_t i) {
        if (donor_count==donors.size()) {
            donor_first=(donor_first+1)%donors.size(); --donor_count;
        }
        donors[(donor_first+donor_count)%donors.size()]=id(i); ++donor_count;
    }
    // Evaluated against live neighbours at eviction time. An unlabelled point can
    // only donate after its first frame, without corroboration, and only if its
    // removal preserves all six bounds of the bucket and its microcell has an anchor.
    bool removable(std::uint32_t i, std::int64_t t) const {
        const Slot& s=slots[i];
        if (!s.first || s.evidence>t || s.visibility!=Evidence::Hit || s.votes || s.outside() ||
            links[i].generation==UINT32_MAX) return false;
        if (!s.surface && (s.supports!=1 || s.direct>=t)) return false;
        const Vec3 xyz=s.xyz();
        const Bucket& b=table[bucket(cm_key(xyz))];
        if (b.count<2) return false;
        const auto micro=detail_key(xyz);
        std::uint32_t anchor=none;
        unsigned bounds=0;
        for (auto j=b.head;j!=none;j=slots[j].next) {
            const auto& other=slots[j];
            if (j==i || other.surface!=s.surface || other.visibility!=Evidence::Hit ||
                other.outside() || other.votes) continue;
            const Vec3 delta=sub(other.xyz(),xyz);
            if (s.surface) {
                if (norm2(delta)<=0.0025*0.0025) return true;
                continue;
            }
            bounds |= (delta.x<=0 ? 1u:0u) | (delta.x>=0 ? 2u:0u) |
                      (delta.y<=0 ? 4u:0u) | (delta.y>=0 ? 8u:0u) |
                      (delta.z<=0 ? 16u:0u) | (delta.z>=0 ? 32u:0u);
            if (detail_key(other.xyz())==micro &&
                (anchor==none || other.first<slots[anchor].first ||
                 (other.first==slots[anchor].first && j<anchor))) anchor=j;
        }
        return bounds==63 && anchor!=none &&
               (slots[anchor].first<s.first || (slots[anchor].first==s.first && anchor<i)) &&
               norm2(sub(slots[anchor].xyz(),xyz))<=witness_distance2;
    }
    bool retire(std::uint32_t i, std::int64_t t) {
        if (!removable(i,t)) return false;
        erase(i,EndReason::CapacityReplaced,t,true);
        return true;
    }
    // Later scans often revisit densely sampled cells after the reserve has stopped
    // detail admission. Use those visits to discover older donors. Revalidate hints
    // at actual eviction because visibility, support, bounds and generations can change.
    void nominate(const Bucket& b,std::int64_t t) {
        if (b.count<4 || nomination_checks>=1024) return;
        auto visit=nomination_cursor++;
        if ((visit & 3u)!=0) return;
        ++nomination_checks;
        auto i=b.head;
        for (unsigned k=(visit/4)%b.count;k>0;--k) i=slots[i].next;
        if (removable(i,t)) hint_donor(i);
    }
    bool borrow(std::int64_t t) {
        // A rolling scan continues finding donors older than the finite hint ring.
        for (unsigned trial=0;trial<8 && global_checks<global_checks_per_frame;++trial) {
            ++global_checks;
            std::uint32_t i;
            if (donor_count && trial<4) {
                const auto ref=donors[donor_first];
                donor_first=(donor_first+1)%donors.size(); --donor_count;
                if (!valid(ref)) continue;
                i=static_cast<std::uint32_t>(ref.value);
            } else {
                i=donor_cursor;
                donor_cursor=(donor_cursor+1)%slots.size();
            }
            if (retire(i,t)) {++counts.new_bucket_replaced;return true;}
        }
        if (global_checks==global_checks_per_frame) ++counts.replacement_budget_skipped;
        return false;
    }
    // On a full pool a new centimetre cell can also borrow from the interior of
    // a dense *other* cell. Two measured neighbours must bracket the donor
    // within 0.5 mm of their segment. The six extrema and the other samples stay.
    bool locally_bracketed(std::uint32_t i,const Bucket& b,std::int64_t t) const {
        const auto& s=slots[i];
        if(b.count<6 || !s.first || s.surface || s.supports!=1 || s.direct>=t ||
           s.visibility!=Evidence::Hit || s.evidence>t || s.votes || s.outside() ||
           links[i].generation==UINT32_MAX) return false;
        constexpr double reach2=.0035*.0035,perpendicular2=.0005*.0005;
        std::array<Vec3,25> neighbours;
        unsigned count=0,bounds=0;
        Vec3 nearest{};
        double closest=reach2;
        for(auto j=b.head;j!=none;j=slots[j].next) {
            const auto& other=slots[j];
            if(j==i || other.surface || other.visibility!=Evidence::Hit || other.outside() ||
               other.votes || other.evidence>t) continue;
            const auto d=sub(other.xyz(),s.xyz());
            const auto ds=norm2(d);
            if(ds>reach2 || ds==0) continue;
            neighbours[count++]=d;
            bounds|=(d.x<=0?1u:0u)|(d.x>=0?2u:0u)|(d.y<=0?4u:0u)|
                    (d.y>=0?8u:0u)|(d.z<=0?16u:0u)|(d.z>=0?32u:0u);
            if(ds<=closest){closest=ds;nearest=d;}
        }
        if(count<3 || bounds!=63) return false;
        for(unsigned j=0;j<count;++j) {
            const auto& other=neighbours[j];
            const double opposite=dot(nearest,other);
            if(opposite>=0 || opposite*opposite<.49*closest*norm2(other)) continue;
            const auto span=sub(other,nearest);
            const double cross2=closest*norm2(other)-opposite*opposite;
            if(cross2<=perpendicular2*norm2(span)) return true;
        }
        return false;
    }
    bool borrow_neighbourhood(std::int64_t t,bool weak_detail=false) {
        if(!cfg.coverage_neighbour_donors) return false;
        // Two candidate slots per request. The multiplicative sequence distributes
        // reads over the occupied pool instead of repeatedly thinning one old patch.
        // Density-weighted slot sampling favours cells with many remaining supports.
        // Weak occupied cells use their own smaller budget. They cannot consume a new-cell probe.
        auto& work=weak_detail ? weak_work : neighbourhood_work;
        const unsigned limit=weak_detail ? 512 : 4096;
        for(unsigned k=0;k<2 && work<limit;++k){
            const std::uint32_t hash=++neighbourhood_cursor*2654435761U;
            const auto i=static_cast<std::uint32_t>((std::uint64_t(hash)*slots.size())>>32);
            ++work;++counts.neighbourhood_probes;
            const auto& s=slots[i];
            if(!s.first) continue;
            const auto cell=bucket(cm_key(s.xyz()));
            if(cell==none || table[cell].count<6) continue;
            // In denser cells, try two additional occupants of this same verified neighbourhood.
            const unsigned tries=table[cell].count>=8 ? 3 : 1;
            auto j=i;
            for(unsigned q=0;q<tries;++q) {
                if(locally_bracketed(j,table[cell],t)){
                    erase(j,EndReason::CapacityReplaced,t,true);
                    ++counts.neighbourhood_replaced;
                    if(weak_detail) ++counts.weak_detail_replaced;
                    else ++counts.new_bucket_replaced;
                    return true;
                }
                j=slots[j].next;
                if(j==none)j=table[cell].head;
            }
        }
        return false;
    }
    // In a room where the new wall is as distant as the retained surface,
    // redistribute excess density between cells of comparable horizontal range.
    // A three-point gap leaves the donor populated and prevents back-and-forth swaps.
    bool borrow_peer(Vec3 incoming,std::int64_t t,unsigned incoming_count) {
        const double radius=std::sqrt(horizontal2(sub(incoming,base)));
        const double near=std::max(0.,radius-.15), far=radius+.15;
        for(unsigned attempt=0;attempt<8 && peer_probes<8192;++attempt) {
            ++peer_probes;
            const std::uint32_t hash=++peer_cursor*2654435761U;
            const auto i=static_cast<std::uint32_t>((std::uint64_t(hash)*slots.size())>>32);
            const auto& s=slots[i];
            if(!s.first || s.evidence>t || s.surface || s.votes || s.visibility!=Evidence::Hit ||
               t-s.direct<1000000000LL || links[i].generation==UINT32_MAX) continue;
            const double distance2=horizontal2(sub(anchor.to_map(s.xyz()),base));
            if(distance2<near*near || distance2>far*far) continue;
            const auto b=bucket(cm_key(s.xyz()));
            if(b==none || table[b].count<incoming_count+3) continue;
            erase(i,EndReason::CapacityReplaced,t,true);
            if(incoming_count) ++counts.local_detail_replaced;
            else ++counts.new_bucket_replaced;
            return true;
        }
        return false;
    }
    bool borrow_farther(Vec3 incoming,std::int64_t t,bool new_cell,bool protect_near_detail=false) {
        if (!far_order_ns || t-far_order_ns>=500000000LL) {
            far_blocks.clear();
            for (const auto& item:blocks) {
                const auto k=item.first;
                const auto center=anchor.to_map({(k.x+.5)*block_m,(k.y+.5)*block_m,(k.z+.5)*block_m});
                far_blocks.emplace_back(horizontal2(sub(center,base)),k);
            }
            std::sort(far_blocks.begin(),far_blocks.end(),[](const auto& a,const auto& b){return a.first>b.first;});
            far_order_ns=t;far_block=0;far_slot=none;
        }
        const double incoming_radius=std::sqrt(horizontal2(sub(incoming,base)));
        // Old, more distant returns are the first choice. Reserve a small number
        // of admissions for genuinely new cells when every measured surface is near.
        const bool novelty=new_cell && novelty_admissions<128;
        for(unsigned step=0;step<24 && far_work<32768 && far_block<far_blocks.size();++step) {
            ++far_work;
            const auto& entry=far_blocks[far_block];
            // A closer incoming request later in the same scan can still use this
            // block. Do not consume the distance cursor on an impossible offer.
            if(!novelty && std::sqrt(entry.first)+half_diagonal<=incoming_radius+.10) return false;
            const auto it=blocks.find(entry.second);
            if (it==blocks.end()) {++far_block;far_slot=none;continue;}
            const auto i=far_slot==none ? it->second.head : far_slot;
            const auto& s=slots[i];
            // A deletion between frames can recycle our cursor into another block.
            if (!s.first || !(block_key(cm_key(s.xyz()))==entry.second)) {
                ++far_block;far_slot=none;continue;
            }
            far_slot=links[i].next;
            if (far_slot==none) ++far_block;
            if (s.direct>=t || s.evidence>t || s.surface || s.votes ||
                links[i].generation==UINT32_MAX) continue;
            const auto p=anchor.to_map(s.xyz());
            const bool farther=horizontal2(sub(p,base))>(incoming_radius+.10)*(incoming_radius+.10);
            const auto age=t-s.direct;
            // At arm and approach distances keep a lone cm representative when
            // the receiver already has a sample. New coverage may still take its slot.
            if(protect_near_detail && !new_cell && horizontal2(sub(p,base))<4. &&
               table[bucket(cm_key(s.xyz()))].count==1) continue;
            if (!farther && (!novelty || age<5000000000LL)) continue;
            if (!farther && s.visibility==Evidence::Occluded) continue;
            erase(i,EndReason::CapacityReplaced,t,true);
            ++counts.far_replaced;
            if(!farther) ++novelty_admissions;
            return true;
        }
        return false;
    }
    bool refresh_full_cell(const Bucket& b,Vec3 measurement,std::uint32_t surface,std::int64_t t) {
        double closest=std::numeric_limits<double>::infinity();
        std::uint32_t victim=none;
        for(auto i=b.head;i!=none;i=slots[i].next) {
            const auto& s=slots[i];
            if(s.surface!=surface || s.visibility!=Evidence::Hit || s.votes || s.evidence>t ||
               links[i].generation==UINT32_MAX || t-s.direct<2000000000LL) continue;
            const auto dist=norm2(sub(s.xyz(),measurement));
            if(dist<closest) {closest=dist;victim=i;}
        }
        if(victim==none) return false;
        erase(victim,EndReason::CapacityReplaced,t,true);
        ++counts.stale_cell_replaced;
        return true;
    }
    bool redistribute(const Bucket& b,std::int64_t t) {
        if (b.count<2) return false;
        auto i=b.head;
        for (unsigned k=local_cursor++%b.count;k>0;--k) i=slots[i].next;
        for (unsigned k=0;k<std::min(4u,b.count) && local_checks<local_checks_per_frame;++k) {
            ++local_checks;
            if (retire(i,t)) {++counts.local_detail_replaced;return true;}
            i=slots[i].next;
            if (i==none) i=b.head;
        }
        if (local_checks==local_checks_per_frame) ++counts.replacement_budget_skipped;
        return false;
    }
    void hit(Slot& s,std::int64_t t) {
        if (s.direct<t && s.supports<UINT16_MAX) ++s.supports;
        s.direct=std::max(s.direct,t);
        if(t<s.evidence) return;
        s.evidence=t; s.visibility=Evidence::Hit; s.cancel_pass();
    }

    // Test the linearly interpolated trajectory, including an interior tangency and expiry
    // before re-entry. Work in elapsed nanoseconds to preserve precision of absolute ROS times.
    bool expired(Slot& s,Vec3 a,Vec3 b,std::int64_t t0,std::int64_t t1,bool gap) const {
        const double radius2=cfg.radius_m*cfg.radius_m;
        const auto p=anchor.to_map(s.xyz());
        auto d=sub(b,a), offset=sub(a,p);
        d.z=offset.z=0;
        const bool start_out=horizontal2(offset)>radius2, end_out=horizontal2(sub(b,p))>radius2;
        if (gap) {s.set_outside(end_out?t1:0); return false;}
        const double length2=norm2(d);
        const auto elapsed=t1-t0;
        if (start_out && !s.outside()) s.set_outside(t0);
        if (length2>0) {
            const double projection=-dot(offset,d)/length2;
            const double clamped=std::clamp(projection,0.0,1.0);
            const Vec3 nearest{offset.x+clamped*d.x,offset.y+clamped*d.y,offset.z+clamped*d.z};
            if (norm2(nearest)<=radius2) {
                const Vec3 line_nearest{offset.x+projection*d.x,offset.y+projection*d.y,offset.z+projection*d.z};
                const double half=std::sqrt(std::max(0.0,(radius2-norm2(line_nearest))/length2));
                const double enter=std::clamp(projection-half,0.0,1.0);
                if (start_out && s.outside() && (t0-s.outside())+enter*elapsed>cfg.outside_ns)
                    return true;
                const double exit=std::clamp(projection+half,0.0,1.0);
                s.set_outside(end_out?t0+static_cast<std::int64_t>(std::ceil(exit*elapsed)):0);
            }
        }
        if (!end_out) s.set_outside(0);
        return s.outside() && t1-s.outside()>=cfg.outside_ns;
    }
    void advance(Vec3 current,std::int64_t now,bool gap) {
        for (auto it=blocks.begin();it!=blocks.end();) {
            auto& blk=it->second;
            auto k=it->first;
            Vec3 center{(k.x+0.5)*block_m,(k.y+0.5)*block_m,(k.z+0.5)*block_m};
            center=anchor.to_map(center);
            const bool height_inside=blk.min_z>=current.z && blk.max_z<=current.z+cfg.height_m;
            const double inner=cfg.radius_m-half_diagonal;
            bool inside=height_inside && inner>=0 && horizontal2(sub(current,center))<=inner*inner;
            if (inside && blk.inside) {++it;continue;}
            // A stationary robot often puts millions of points in blocks touching
            // the 4 m boundary. A distance margin measured from the actual points
            // proves both ends of this entire interpolated segment keep their prior
            // classifications. The earliest outstanding expiry still has a deadline.
            if(height_inside && blk.certified &&
               (!blk.earliest || (!gap && now-blk.earliest<cfg.outside_ns)) &&
               horizontal2(sub(base,blk.checked_origin))<blk.radial_margin*blk.radial_margin &&
               horizontal2(sub(current,blk.checked_origin))<blk.radial_margin*blk.radial_margin) {
                ++it;continue;
            }
            // A conservative segment-to-containing-sphere bound for unchanged outside blocks.
            auto delta=sub(current,base), rel=sub(center,base);
            delta.z=rel.z=0;
            const double movement=norm2(delta);
            double f=movement>0?std::clamp(dot(rel,delta)/movement,0.0,1.0):0.0;
            Vec3 nearest{rel.x-f*delta.x,rel.y-f*delta.y,rel.z-f*delta.z};
            double outer=cfg.radius_m+half_diagonal;
            bool outside=norm2(nearest)>outer*outer;
            if (height_inside && !gap && outside && blk.outside && blk.earliest && now-blk.earliest<cfg.outside_ns) {
                ++it;continue;
            }
            blk.earliest=0;
            blk.min_z=std::numeric_limits<double>::infinity();
            blk.max_z=-std::numeric_limits<double>::infinity();
            double nearest_outside=std::numeric_limits<double>::infinity();
            blk.max_inside_r2=0;
            for (auto i=blk.head;i!=none;) {
                const auto next=links[i].next;
                const auto point=anchor.to_map(slots[i].xyz());
                const auto z=point.z;
                if (z<current.z || z>current.z+cfg.height_m)
                    erase(i,EndReason::OutsideHeight,now,false);
                else if (expired(slots[i],base,current,counts.pose_ns,now,gap))
                    erase(i,EndReason::OutsideTimeout,now,false);
                else {
                    blk.include_z(z);
                    const double r2=horizontal2(sub(point,current));
                    if(r2<=cfg.radius_m*cfg.radius_m) blk.max_inside_r2=std::max(r2,blk.max_inside_r2);
                    else nearest_outside=std::min(r2,nearest_outside);
                    const auto since=slots[i].outside();
                    if (since && (!blk.earliest || since<blk.earliest)) blk.earliest=since;
                }
                i=next;
            }
            blk.checked_origin=current;blk.certified=true;
            blk.radial_margin=std::min(cfg.radius_m-std::sqrt(blk.max_inside_r2),
                                       std::sqrt(nearest_outside)-cfg.radius_m);
            blk.inside=inside; blk.outside=outside;
            if (blk.head==none) it=blocks.erase(it);
            else ++it;
        }
    }
};

Memory::Memory(Config cfg):impl_(new Impl(cfg)) {}
Memory::~Memory()=default;
bool Memory::set_anchor_to_map(const std::array<double,12>& row_major_3x4) {
    auto& m=*impl_;
    return m.slots.empty() && !m.counts.pose_ns && m.anchor.set(row_major_3x4);
}
void Memory::restore_full_history(std::istream& input,const Stats& prior,std::int64_t cutoff,
                                  std::uint32_t expected_crc,std::vector<std::uint32_t>* inherited_generations) {
    auto& m=*impl_;
    if (!m.slots.empty() || m.counts.pose_ns || !prior.session || !prior.revision ||
        prior.points!=m.cfg.capacity || cutoff<=0)
        throw std::invalid_argument("handoff requires an empty destination and a full source pool");
    if(inherited_generations) {inherited_generations->clear();inherited_generations->reserve(prior.points);}
    const std::uint16_t endian=1;
    if (*reinterpret_cast<const std::uint8_t*>(&endian)!=1)
        throw std::runtime_error("unsupported handoff byte order");
    // Little-endian record: ID, surface, XYZ32, first/direct/evidence ns, supports, evidence.
    // Decode fields individually: the packed external layout is 51 bytes without padding.
    constexpr size_t size=51;
    std::array<unsigned char,size*512> bytes;
    std::array<std::uint32_t,256> crc_table{};
    for (unsigned i=0;i<crc_table.size();++i) {
        auto v=i;
        for(unsigned bit=0;bit<8;++bit) v=(v>>1)^((v&1U)?0xedb88320U:0U);
        crc_table[i]=v;
    }
    std::uint32_t crc=0xffffffffU;
    for (std::uint32_t first=0;first<prior.points;) {
        const auto n=std::min<std::uint32_t>(512,prior.points-first);
        if (!input.read(reinterpret_cast<char*>(bytes.data()),n*size))
            throw std::runtime_error("truncated handoff records");
        for (size_t k=0;k<n*size;++k) crc=(crc>>8)^crc_table[(crc^bytes[k])&255U];
        for (std::uint32_t j=0;j<n;++j) {
            Slot s;
            std::uint64_t id;
            const auto r=bytes.data()+j*size;
            auto read=[&](size_t offset,auto& value){std::memcpy(&value,r+offset,sizeof(value));};
            read(0,id);read(8,s.surface);read(12,s.x);read(16,s.y);read(20,s.z);
            read(24,s.first);read(32,s.direct);read(40,s.evidence);read(48,s.supports);
            const auto i=first+j,generation=static_cast<std::uint32_t>(id>>32);
            if (static_cast<std::uint32_t>(id)!=i || !generation || !valid_position(s.xyz()) ||
                s.first<=0 || s.first>s.direct || s.direct>s.evidence || s.evidence>cutoff ||
                !s.supports || r[50]>static_cast<unsigned>(Evidence::Passes))
                throw std::runtime_error("invalid historical slot or evidence");
            s.visibility=static_cast<Evidence>(r[50]);
            if(inherited_generations) inherited_generations->push_back(generation);
            const auto key=cm_key(s.xyz());
            const auto bi=m.bucket(key);
            if (bi==none || m.table[bi].count>=m.cfg.bucket_limit)
                throw std::runtime_error("handoff exceeds bucket capacity");
            auto& b=m.table[bi];
            if (!b.count) {++m.counts.buckets;}
            const auto coarse=block_key(key);
            auto& block=m.blocks[coarse];
            if(!b.count) block.mark_subcell(subcell_index(key,coarse));
            if (m.blocks.size()>m.block_limit) throw std::runtime_error("handoff exceeds block limit");
            s.next=b.first();b.head=i;++b.count;
            m.slots.push_back(s);m.links.push_back({block.head,none,generation});
            if (block.head!=none) m.links[block.head].prev=i;
            block.head=i;block.inside=false;block.include_z(m.anchor.to_map(s.xyz()).z);
        }
        first+=n;
    }
    if (input.peek()!=std::char_traits<char>::eof() || (crc^0xffffffffU)!=expected_crc)
        throw std::runtime_error("handoff extent or checksum mismatch");
    const auto initialized=m.counts;
    m.counts=prior;m.counts.buckets=initialized.buckets;
    m.counts.fixed_bytes=initialized.fixed_bytes;
    m.counts.coverage_reserve_slots=initialized.coverage_reserve_slots;
    m.counts.frame_ns=m.counts.pose_ns=0;
    for(std::size_t i=0;i<m.slots.size();i+=chunk_slots)
        m.chunk_versions[i/chunk_slots]=m.counts.revision;
    // No unobserved trajectory or partial pass vote is reconstructed across a handoff.
    // All restored direct observations remain dated at their actual source times.
}
void Memory::reset() {
    auto& m=*impl_;
    std::fill(m.table.begin(),m.table.end(),Bucket{});
    m.slots.clear(); m.links.clear(); m.blocks.clear(); m.free_head=none;
    m.anchor={};m.far_blocks.clear();m.far_order_ns=0;m.far_slot=none;m.far_block=0;m.details={};m.new_cells={};
    m.growth={};m.refresh={};m.query_blocks.clear();m.chunk_versions.fill(0);m.removal_versions.fill(0);
    m.delta_head=0;
    m.peer_probes=m.peer_cursor=0;
    m.event_count=m.event_next=m.donor_count=m.donor_first=0;
    m.donor_cursor=m.local_cursor=m.nomination_cursor=m.neighbourhood_cursor=m.frame_sequence=0;
    auto bytes=m.counts.fixed_bytes;
    auto reserve=m.counts.coverage_reserve_slots;
    m.counts={};m.counts.session=new_session();m.counts.fixed_bytes=bytes;m.frame_open=false;
    m.counts.coverage_reserve_slots=reserve;m.interrupted=false;m.continuity_start=m.last_clear=0;
}
void Memory::interrupt_pose_continuity() {
    impl_->interrupted=true;
    impl_->frame_open=false;
}
bool Memory::update_pose(std::int64_t t,Vec3 base) {
    auto& m=*impl_;
    if (t<=0 || !valid_position(base) || t<m.counts.pose_ns ||
        (t==m.counts.pose_ns && !equal(base,m.base))) {m.frame_open=false;return false;}
    if (t==m.counts.pose_ns) return !m.interrupted;
    bool gap=m.counts.pose_ns && (m.interrupted || t-m.counts.pose_ns>m.cfg.max_pose_gap_ns);
    m.interrupted=false;
    if (gap || !m.counts.pose_ns) m.continuity_start=t;
    if (gap) ++m.counts.pose_gaps;
    if (m.counts.pose_ns) m.advance(base,t,gap);
    m.frame_open=false;m.base=base;m.counts.pose_ns=t;++m.counts.revision;return true;
}
bool Memory::begin_frame(std::int64_t t,Vec3 base) {
    auto& m=*impl_;m.frame_open=false;
    if (t<=m.counts.frame_ns || !update_pose(t,base)) {++m.counts.stale_frames;return false;}
    m.open_frame(t,m.base);return true;
}
bool Memory::begin_lagged_frame(std::int64_t t,Vec3 source_base) {
    auto& m=*impl_;m.frame_open=false;
    if (t<=m.counts.frame_ns || t<m.continuity_start || t<=m.last_clear ||
        t>=m.counts.pose_ns || m.interrupted || !valid_position(source_base)) {
        ++m.counts.stale_frames;return false;
    }
    const auto lag=m.counts.pose_ns-t;
    if(lag>250000000 || lag>m.cfg.max_pose_gap_ns || lag>=m.cfg.outside_ns) {
        ++m.counts.stale_frames;return false;
    }
    m.open_frame(t,source_base);return true;
}
std::optional<PointId> Memory::insert(Vec3 point,std::uint32_t surface) {
    auto& m=*impl_;
    point=m.anchor.measurement_to_anchor(point);
    if (!m.frame_open || !valid_position(point)) {++m.counts.invalid_rejected;return {};}
    // Index precisely the stored measurement, including float rounding on a bin boundary.
    point={static_cast<float>(point.x),static_cast<float>(point.y),static_cast<float>(point.z)};
    const double radius2=m.cfg.radius_m*m.cfg.radius_m;
    const auto map_point=m.anchor.to_map(point);
    auto in_cylinder=[&](Vec3 origin) {
        return horizontal2(sub(map_point,origin))<=radius2 && map_point.z>=origin.z &&
               map_point.z<=origin.z+m.cfg.height_m;
    };
    if (!in_cylinder(m.base) || (m.counts.frame_ns!=m.counts.pose_ns && !in_cylinder(m.frame_base))) {
        ++m.counts.range_rejected;return {};
    }
    const auto key=cm_key(point), block=block_key(key);
    auto bi=m.bucket(key);
    if (bi==none) {++m.counts.index_rejected;return {};}
    const auto t=m.counts.frame_ns;
    const bool bucket_full=m.table[bi].count>=m.cfg.bucket_limit;
    const bool raw_distance_policy=!surface && m.cfg.coverage_reserve_fraction==0 &&
                                   m.cfg.coverage_neighbour_donors;
    bool witnessed=false;
    if(raw_distance_policy) {
        // Corroborate exact stored XYZ independently of capacity and replacement
        // budgets. Nearby distinct returns retain their own position and identity.
        for(auto i=m.table[bi].first();i!=none;i=m.slots[i].next) {
            auto& s=m.slots[i];
            if(!s.surface && equal(point,s.xyz())) {
                m.hit(s,t);++m.counts.merged;++m.counts.revision;return m.id(i);
            }
        }
        if(bucket_full) {
            if(!m.refresh.consider(full_cell_budget)) {
                ++m.counts.replacement_budget_skipped;++m.counts.bucket_rejected;return {};
            }
            if(!m.refresh_full_cell(m.table[bi],point,0,t)) {++m.counts.bucket_rejected;return {};}
            ++m.refresh.spent;
        } else if(m.free_head==none && m.slots.size()==m.cfg.capacity) {
            if(!m.growth.consider(growth_budget)) {
                ++m.counts.replacement_budget_skipped;++m.counts.pool_rejected;return {};
            }
            const auto current_count=m.table[bi].count;
            if(!m.borrow_farther(map_point,t,current_count==0,true) && !m.borrow_peer(map_point,t,current_count)) {
                ++m.counts.pool_rejected;return {};
            }
            ++m.growth.spent;
        }
    } else {
    const bool reserve=m.cfg.capacity-m.counts.points<=m.counts.coverage_reserve_slots;
    const bool occupied=m.table[bi].count!=0;
    const bool needs_replacement=occupied ? (bucket_full || reserve) :
        (m.free_head==none && m.slots.size()==m.cfg.capacity);
    auto& quota=occupied?m.details:m.new_cells;
    if(needs_replacement && !quota.consider(occupied?detail_budget:new_cell_budget)) {
        for(auto i=m.table[bi].first();i!=none;i=m.slots[i].next) {
            auto& s=m.slots[i];
            if(s.surface==surface && (surface ? norm2(sub(point,s.xyz()))<=.001*.001 : equal(point,s.xyz()))) {
                m.hit(s,t);++m.counts.merged;++m.counts.revision;return m.id(i);
            }
        }
        if(bucket_full) ++m.counts.bucket_rejected;
        else if(m.counts.points==m.cfg.capacity) ++m.counts.pool_rejected;
        else ++m.counts.coverage_reserve_rejected;
        ++m.counts.replacement_budget_skipped;return {};
    }
    bool previous_frame=false;
    bool new_detail=true;
    double closest2=std::numeric_limits<double>::infinity();
    const bool pressured=reserve || bucket_full;
    std::uint32_t renewal=none;
    double renewal_distance=witness_distance2;
    const auto micro=detail_key(point);
    for (auto i=m.table[bi].first();i!=none;i=m.slots[i].next) {
        auto& s=m.slots[i];
        if (s.surface!=surface) continue;
        const double dist=norm2(sub(point,s.xyz()));
        if (pressured) {
            if(m.table[bi].count<=2) {
                closest2=std::min(closest2,dist);
                previous_frame|=s.first<t;
            }
            const bool same_detail=detail_key(s.xyz())==micro;
            if (same_detail || dist<=witness_distance2) new_detail=false;
            if (!surface && same_detail && dist<=renewal_distance && s.supports==1 &&
                s.visibility==Evidence::Hit && t-s.direct>=1000000000LL && !s.outside()) {
                renewal=i; renewal_distance=dist;
            }
        }
        if (dist==0 || (surface && dist<=0.001*0.001)) {
            m.hit(s,t);++m.counts.merged;++m.counts.revision;return m.id(i);
        }
        if (dist<=(surface ? 0.0025*0.0025 : witness_distance2)) witnessed=true;
    }
    if (reserve && occupied) m.nominate(m.table[bi],t);
    if (m.table[bi].count && (bucket_full || reserve)) {
        bool reused=false;
        if (new_detail) reused=m.redistribute(m.table[bi],t);
        else if (renewal!=none) {
            // Replace an old redundant sample with this distinct, directly measured
            // XYZ. Never transfer support count, visibility or identity between them.
            if (m.renewal_checks<256) {
                ++m.renewal_checks;
                reused=m.retire(renewal,t);
                if (reused) ++m.counts.measurement_renewed;
            } else ++m.counts.replacement_budget_skipped;
        }
        // A one- or two-point cell at full capacity can have no local donor. Admit
        // distinct measured detail observed in a later frame, at most a third sample
        // and always within the configured cell limit. Rotate the inter-cell priority.
        if(!reused && !bucket_full && !surface && m.cfg.coverage_neighbour_donors &&
           m.counts.points==m.cfg.capacity && m.table[bi].count<=2 && previous_frame &&
           new_detail && closest2>.0025*.0025) {
            ++m.counts.weak_detail_requests;
            if(((Hash{}(key)+m.frame_sequence)&7u)==0)
                reused=m.borrow_neighbourhood(t,true);
        }
        if (!reused && bucket_full && (new_detail || renewal!=none))
            reused=m.refresh_full_cell(m.table[bi],point,surface,t);
        if (!reused && !bucket_full && new_detail && m.counts.points==m.cfg.capacity)
            reused=m.borrow_farther(map_point,t,false);
        if (reused) ++m.details.spent;
        if (!reused) {
            if (bucket_full) ++m.counts.bucket_rejected;
            else if (m.counts.points==m.cfg.capacity) ++m.counts.pool_rejected;
            else ++m.counts.coverage_reserve_rejected;
            return {};
        }
    }
    }
    // Deleting the last point of a donor bucket back-shifts the hash cluster.
    // Reacquire the destination even if storage is already free.
    bi=m.bucket(key);
    if (bi==none) {++m.counts.index_rejected;return {};}
    if (m.blocks.size()>=m.block_limit && m.blocks.find(block)==m.blocks.end()) {
        ++m.counts.index_rejected;return {};
    }
    if (m.free_head==none && m.slots.size()==m.cfg.capacity) {
        if (m.table[bi].count || (!m.borrow(t) && !m.borrow_neighbourhood(t) && !m.borrow_farther(map_point,t,true))) {++m.counts.pool_rejected;return {};}
        ++m.new_cells.spent;
        bi=m.bucket(key);
        if (bi==none) {++m.counts.index_rejected;return {};}
    }
    auto& blk=m.blocks[block]; // allocate directory entry before claiming the point slot
    std::uint32_t i;
    if (m.free_head!=none) {i=m.free_head;m.free_head=m.slots[i].next;}
    else {i=static_cast<std::uint32_t>(m.slots.size());m.slots.emplace_back();m.links.emplace_back();}
    auto& b=m.table[bi];
    if (!b.count) {++m.counts.buckets;blk.mark_subcell(subcell_index(key,block));}
    Slot& s=m.slots[i];s={};
    s.x=static_cast<float>(point.x);s.y=static_cast<float>(point.y);s.z=static_cast<float>(point.z);
    s.first=t;m.hit(s,t);s.surface=surface;s.next=b.first();
    b.head=i;++b.count;
    auto& l=m.links[i];l.prev=none;l.next=blk.head;
    if (blk.head!=none) m.links[blk.head].prev=i;
    blk.head=i;
    blk.include_z(map_point.z);
    blk.admit_xy(map_point,m.cfg.radius_m);
    // Added point is proven in range; invalidate a previous outside-block certificate.
    blk.outside=false;
    ++m.counts.points;++m.counts.revision;
    m.chunk_versions[i/chunk_slots]=m.counts.revision;
    m.mark_geometry(i);
    if (witnessed) m.hint_donor(i);
    return m.id(i);
}
bool Memory::observe(PointId ref,std::int64_t t,Evidence ev) {
    auto& m=*impl_;
    if (!m.valid(ref) || ev==Evidence::Unknown || t<=0 || t>m.counts.pose_ns) return false;
    auto i=static_cast<std::uint32_t>(ref.value);
    auto& s=m.slots[i];
    if (t<s.evidence || (t==s.evidence && (ev!=Evidence::Hit || s.visibility==Evidence::Hit))) return false;
    if (ev==Evidence::Hit) m.hit(s,t);
    else {
        // Shadow never advances votes or last_direct_ns. Only timestamps of actual passes
        // may establish contiguity, so a shadow conservatively cancels pending clearance.
        if (ev==Evidence::Occluded) {s.cancel_pass();}
        if (ev==Evidence::Passes) {
            if (s.outside()) return false;
            if (!s.votes || t-s.evidence>500000000LL) {s.timer=t;s.votes=0;}
            if (s.votes<UINT8_MAX) ++s.votes;
            if (s.votes>=3 && t-s.timer>=200000000LL) {
                m.erase(i,EndReason::Cleared,t,true);++m.counts.revision;return true;
            }
        }
        s.evidence=t;s.visibility=ev;
    }
    ++m.counts.revision;return true;
}
bool Memory::observe_confirmed_free(PointId ref,std::int64_t first,std::int64_t last,
                                    std::uint32_t frames) {
    auto& m=*impl_;
    if(!m.valid(ref) || first<=0 || last<=first || frames<3 ||
       last-first<200000000LL || last-first>3000000000LL || last>m.counts.frame_ns) return false;
    const auto i=static_cast<std::uint32_t>(ref.value);
    const auto& s=m.slots[i];
    // A direct observation or an occlusion during the certified interval wins.
    // Evidence from a newer scan cannot be superseded by delayed free-space data.
    if(first<=s.direct || first<=s.evidence || s.outside()) return false;
    m.erase(i,EndReason::Cleared,last,true);
    return true;
}
std::optional<PointView> Memory::locate(PointId ref) const {
    return impl_->valid(ref)?std::optional<PointView>(impl_->view(static_cast<std::uint32_t>(ref.value))):std::nullopt;
}
std::vector<PointView> Memory::cell_points(Vec3 map_position) const {
    std::vector<PointView> points;
    const auto& m=*impl_;
    const auto p=m.anchor.to_anchor(map_position);
    if(!valid_position(p))return points;
    const auto cell=m.bucket(cm_key(p));
    if(cell==none)return points;
    points.reserve(m.table[cell].count);
    for(auto i=m.table[cell].first();i!=none;i=m.slots[i].next)points.push_back(m.view(i));
    return points;
}

std::vector<PointView> Memory::cube_points(Vec3 center,double edge) const {
    std::vector<PointView> points;
    const auto& m=*impl_;
    if(!finite(center) || !std::isfinite(edge) || edge<=0 || edge>.04) return points;
    const double half=edge*.5;
    const auto c=m.anchor.to_anchor(center),h=m.anchor.extent_to_anchor({half,half,half},center);
    const auto lo=sub(c,h);
    const Vec3 hi{c.x+h.x,c.y+h.y,c.z+h.z};
    if(!valid_position(lo) || !valid_position(hi)) return points;
    const auto a=cm_key(lo),b=cm_key(hi);
    for(auto z=a.z;z<=b.z;++z)for(auto y=a.y;y<=b.y;++y)for(auto x=a.x;x<=b.x;++x) {
        const auto cell=m.bucket({x,y,z});
        if(cell==none) continue;
        for(auto i=m.table[cell].first();i!=none;i=m.slots[i].next) {
            const auto p=m.anchor.to_map(m.slots[i].xyz());
            if(p.x<center.x-half || p.x>=center.x+half ||
               p.y<center.y-half || p.y>=center.y+half ||
               p.z<center.z-half || p.z>=center.z+half) continue;
            points.push_back(m.view(i,p));
        }
    }
    return points;
}

std::vector<Vec3> Memory::block_centres(std::uint32_t& cursor,std::uint32_t limit) const {
    const auto& m=*impl_;
    std::vector<Vec3> out;
    if(!limit) return out;
    if(cursor==0 || m.query_blocks.empty()) {
        m.query_blocks.clear();m.query_blocks.reserve(m.blocks.size());
        for(const auto& item:m.blocks) m.query_blocks.push_back(item.first);
    }
    const auto end=std::min<std::size_t>(m.query_blocks.size(),std::size_t(cursor)+limit);
    out.reserve(end>=cursor?end-cursor:0);
    for(;cursor<end;++cursor) {
        const auto k=m.query_blocks[cursor];
        if(m.blocks.find(k)!=m.blocks.end())
            out.push_back(m.anchor.to_map({(k.x+.5)*block_m,(k.y+.5)*block_m,(k.z+.5)*block_m}));
    }
    if(cursor>=m.query_blocks.size()) cursor=0;
    return out;
}

Vec3 Memory::block_half_extent() const {
    const auto& a=impl_->anchor.forward;
    constexpr double h=block_m*.5;
    return {h*(std::abs(a[0])+std::abs(a[1])+std::abs(a[2])),
            h*(std::abs(a[4])+std::abs(a[5])+std::abs(a[6])),
            h*(std::abs(a[8])+std::abs(a[9])+std::abs(a[10]))};
}

std::optional<std::array<std::uint64_t,2>> Memory::occupied_mask(int x,int y,int z) const {
    if(impl_->anchor.active) return {};
    const auto it=impl_->blocks.find({x,y,z});
    return it==impl_->blocks.end() ? std::array<std::uint64_t,2>{} : it->second.occupied;
}

std::vector<PointView> Memory::visibility_sample(std::uint32_t& cursor,std::uint32_t work) const {
    std::vector<PointView> points;
    const auto& m=*impl_;
    const auto n=static_cast<std::uint32_t>(m.slots.size());
    if(!n || !work)return points;
    // Multiplication by an odd integer permutes every slot of a power-of-two domain.
    // Slots outside the current pool consume work too, so runtime stays bounded.
    std::uint32_t domain=1;
    while(domain<n)domain*=2;
    work=std::min({work,domain,4096u});
    points.reserve(work);
    for(std::uint32_t j=0;j<work;++j){
        const auto slot=(cursor++*2654435761u)&(domain-1);
        if(slot<n && m.slots[slot].first)points.push_back(m.view(slot));
    }
    return points;
}

Region Memory::region(Vec3 center,Vec3 half,std::size_t limit) const {
    Region out;
    const auto& m=*impl_;
    if (!(m.anchor.active?finite(center):valid_position(center)) || !finite(half) || half.x<0 || half.y<0 || half.z<0)
        return out;
    limit=std::min<std::size_t>(limit,4096);out.points.reserve(limit);
    const auto c=m.anchor.to_anchor(center), h=m.anchor.extent_to_anchor(half,center);
    const Vec3 lo=sub(c,h), hi{c.x+h.x,c.y+h.y,c.z+h.z};
    for (const auto& item:m.blocks) {
        const auto k=item.first;
        if ((k.x+1)*block_m<lo.x || k.x*block_m>hi.x ||
            (k.y+1)*block_m<lo.y || k.y*block_m>hi.y ||
            (k.z+1)*block_m<lo.z || k.z*block_m>hi.z) continue;
        for (auto i=item.second.head;i!=none;i=m.links[i].next) {
            const auto position=m.anchor.to_map(m.slots[i].xyz());
            const Vec3 d=sub(position,center);
            if (std::abs(d.x)>half.x || std::abs(d.y)>half.y || std::abs(d.z)>half.z) continue;
            if (out.points.size()==limit) {out.truncated=true;return out;}
            out.points.push_back(m.view(i,position));
        }
    }
    return out;
}
std::vector<Event> Memory::history(PointId id,std::size_t limit) const {
    const auto& m=*impl_;
    std::vector<Event> out;
    for (std::size_t j=0;j<m.event_count && out.size()<std::min<std::size_t>(limit,256);++j) {
        const auto& e=m.events[(m.event_next+m.events.size()-1-j)%m.events.size()];
        if (e.id.session==id.session && e.id.value==id.value) out.push_back(e);
    }
    return out;
}
std::vector<PointView> Memory::sample(std::uint32_t& cursor,std::uint32_t work) const {
    const auto& m=*impl_;std::vector<PointView> out;
    const auto n=static_cast<std::uint32_t>(m.slots.size());
    if (!n) {cursor=0;return out;}
    cursor%=n;work=std::min({work,n,65536U});out.reserve(work);
    for (std::uint32_t j=0;j<work;++j) {
        if (m.slots[cursor].first) out.push_back(m.view(cursor));
        if (++cursor==n) cursor=0;
    }
    return out;
}
std::vector<Vec3> Memory::overview(std::uint32_t limit) const {
    const auto& m = *impl_;
    std::vector<Vec3> out;
    limit = std::min(limit, overview_limit);
    if (!limit || !m.counts.points) return out;
    out.reserve(std::min(limit, m.counts.points));
    if (m.counts.points <= limit) {
        for (const auto& block : m.blocks)
            for (auto i = block.second.head; i != none; i = m.links[i].next)
                out.push_back(m.anchor.to_map(m.slots[i].xyz()));
        return out;
    }

    // Give sparse occupied blocks a presence before sampling denser surfaces. Iterating
    // the bounded block directory avoids traversing the linked lists of millions of points.
    std::unordered_set<std::uint32_t> selected;
    selected.reserve(limit);
    auto append = [&](std::uint32_t i) {
        if (i != none && m.slots[i].first && selected.insert(i).second)
            out.push_back(m.anchor.to_map(m.slots[i].xyz()));
    };
    const auto blocks = m.blocks.size();
    const auto block_quota = std::min<std::size_t>(blocks, (limit+1U)/2U);
    std::size_t ordinal = 0;
    for (const auto& item : m.blocks) {
        if (ordinal * block_quota / blocks != (ordinal+1) * block_quota / blocks)
            append(item.second.head);
        ++ordinal;
    }
    const auto slots = m.slots.size();
    const auto strata = std::min(slots, limit-out.size());
    for (std::size_t j = 0; j < strata; ++j) {
        const auto first = j * slots / strata;
        const auto end = (j+1) * slots / strata;
        // Probe evenly inside this stratum for a live point. A map with many holes
        // may legitimately return fewer samples than requested.
        const auto probes = std::min<std::size_t>(end-first, 8);
        for (std::size_t k = 0; k < probes; ++k) {
            const auto before = out.size();
            append(static_cast<std::uint32_t>(first+k*(end-first)/probes));
            if (out.size() != before) break;
        }
    }
    return out;
}

std::uint32_t Memory::allocated_slots() const {
    return static_cast<std::uint32_t>(impl_->slots.size());
}

const std::array<std::uint64_t,Memory::chunk_count>& Memory::chunk_revisions() const {
    return impl_->chunk_versions;
}
const std::array<std::uint64_t,Memory::chunk_count>& Memory::chunk_removal_revisions() const {
    return impl_->removal_versions;
}

bool Memory::read_chunk(std::uint32_t chunk, std::vector<float>& xyz,std::vector<std::uint16_t>* offsets) const {
    xyz.clear();
    if(offsets) offsets->clear();
    if (chunk >= chunk_count) return false;
    const auto first = chunk * chunk_slots;
    const auto end = std::min(first + chunk_slots, allocated_slots());
    if (first >= end) return true;
    xyz.reserve(3U * (end - first));
    if(offsets) offsets->reserve(end-first);
    for (auto i = first; i < end; ++i) {
        const auto& slot = impl_->slots[i];
        if (!slot.first) continue;
        if(offsets) offsets->push_back(static_cast<std::uint16_t>(i-first));
        const auto p=impl_->anchor.to_map(slot.xyz());
        xyz.push_back(static_cast<float>(p.x));
        xyz.push_back(static_cast<float>(p.y));
        xyz.push_back(static_cast<float>(p.z));
    }
    return true;
}

std::uint64_t Memory::delta_head() const { return impl_->delta_head; }

const char* Memory::read_delta(std::uint64_t after,std::uint32_t limit,std::uint64_t& next,
        std::vector<std::uint32_t>& slots,std::vector<float>& xyz) const {
    const auto& m=*impl_;
    next=after;
    slots.clear();
    xyz.clear();
    if(!limit || limit>65536 || after>m.delta_head) return "invalid_request";
    if(m.delta_head-after>m.changed_slots.size()) return "history_gap";
    next=after+std::min<std::uint64_t>(limit,m.delta_head-after);
    slots.reserve(next-after);
    for(auto seq=after;seq<next;++seq)
        slots.push_back(m.changed_slots[seq % m.changed_slots.size()]);
    std::sort(slots.begin(),slots.end());
    slots.erase(std::unique(slots.begin(),slots.end()),slots.end());
    xyz.reserve(3*slots.size());
    for(auto& index:slots) {
        const auto& slot=m.slots[index];
        Vec3 p{};
        if(slot.first) p=m.anchor.to_map(slot.xyz());
        else index|=0x80000000u;
        xyz.push_back(static_cast<float>(p.x));
        xyz.push_back(static_cast<float>(p.y));
        xyz.push_back(static_cast<float>(p.z));
    }
    return "ok";
}

Stats Memory::stats() const {
    Stats out=impl_->counts;out.blocks=static_cast<std::uint32_t>(impl_->blocks.size());return out;
}
}  // namespace g1_spatial_memory
