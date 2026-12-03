#include "g1_spatial_memory/lidar_visibility.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace g1_spatial_memory {
namespace {
constexpr double pi=3.14159265358979323846, cell=2*pi/720.;
constexpr double neighbourhood=.030, near_limit=.40, far_limit=6.;
constexpr int elevation_pad=4; // ceil(neighbourhood / cell)
Vec3 minus(Vec3 a,Vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
double dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
double distance2(Vec3 a,Vec3 b){const auto d=minus(a,b);return dot(d,d);}
double norm(Vec3 a){return std::sqrt(dot(a,a));}
Vec3 along(Vec3 a,Vec3 d,double t){return {a.x+t*d.x,a.y+t*d.y,a.z+t*d.z};}
int key(int i,int j){return j*720+(i%720+720)%720;}
int az_bin(double a){return static_cast<int>(std::floor((a+pi)/cell));}
int el_bin(double e){return static_cast<int>(std::floor((e+pi/2)/cell));}
// Closest points on two closed segments, including collapsed and parallel segments.
double segment_distance2(Vec3 a,Vec3 b,Vec3 c,Vec3 d){
    const auto u=minus(b,a),v=minus(d,c),r=minus(a,c);
    const double A=dot(u,u),E=dot(v,v),B=dot(u,v),C=dot(u,r),F=dot(v,r);
    double s=0,t=0;
    if(A>1e-12){
        if(E<1e-12) s=std::clamp(-C/A,0.,1.);
        else {
            const double den=A*E-B*B;
            if(den>1e-12) s=std::clamp((B*F-C*E)/den,0.,1.);
            t=(B*s+F)/E;
            if(t<0){t=0;s=std::clamp(-C/A,0.,1.);}
            else if(t>1){t=1;s=std::clamp((B-C)/A,0.,1.);}
        }
    } else if(E>1e-12) t=std::clamp(F/E,0.,1.);
    const auto delta=minus(along(a,u,s),along(c,v,t)); return dot(delta,delta);
}
}

bool accepted_lidar_interval(std::int64_t elapsed_ns){
    return elapsed_ns>=75000000 && elapsed_ns<=325000000;
}

bool slow_scan(const std::array<ScanPose,3>& p){
    for(size_t i=0;i<3;++i){
        double qn=0;for(double x:p[i].xyzw)qn+=x*x;
        if(!std::isfinite(qn)||std::abs(qn-1.)>.0001||!std::isfinite(norm(p[i].xyz)))return false;
        for(size_t j=0;j<i;++j){
            // Registered XYZ already includes LIO motion compensation. World
            // ray geometry depends on the sensor origin, not its orientation.
            if(norm(minus(p[i].xyz,p[j].xyz))>.005)return false;
        }
    }
    return true;
}

bool body_shadows(Vec3 origin,Vec3 target,const std::vector<LidarCapsule>& body){
    const auto ray=minus(target,origin);const double range=norm(ray);
    if(body.empty() || !std::isfinite(range) || range<near_limit)return true;
    for(const auto& cap:body){
        // The sensor is on the head. Only its own launch housing can contain the ray origin.
        const auto from=cap.sensor_housing?along(origin,ray,.22/range):origin;
        if(segment_distance2(from,target,cap.a,cap.b)<=cap.radius*cap.radius)return true;
    }
    return false;
}

LidarVisibility::LidarVisibility(Vec3 origin,const std::vector<Vec3>& returns,bool index_directions):origin_(origin){
    if(returns.size()>24576)return; // Never silently discard close echoes in a crowded or oversized scan.
    returns_=returns;
    if(index_directions)prepare_directions();
}

void LidarVisibility::prepare_directions() const{
    if(indexed_)return;
    indexed_=true;
    for(auto p:returns_){
        const auto v=minus(p,origin_);const double r=norm(v);
        if(!std::isfinite(r)||r<.02)continue;
        const double a=std::atan2(v.y,v.x),e=std::atan2(v.z,std::hypot(v.x,v.y));
        auto& c=cells_[key(az_bin(a),el_bin(e))];
        if(c.rays.size()>=24)c.crowded=true;else c.rays.push_back({a,e,r});
    }
}

Evidence LidarVisibility::classify(Vec3 target) const{
    const auto v=minus(target,origin_);const double r=norm(v);
    if(!std::isfinite(r)||r<near_limit||r>far_limit)return Evidence::Unknown;
    const double a=std::atan2(v.y,v.x),e=std::atan2(v.z,std::hypot(v.x,v.y)),ce=std::cos(e);
    if(ce<.6)return Evidence::Unknown; // Exclude polar directions rather than widening an unbounded search.
    const int ai=az_bin(a),ei=el_bin(e);
    const int az_pad=static_cast<int>(std::ceil(neighbourhood/(ce*cell)));
    double nearest=1.,lo=std::numeric_limits<double>::max(),hi=0.;
    unsigned quadrants=0,count=0;
    for(int j=ei-elevation_pad;j<=ei+elevation_pad;++j)for(int i=ai-az_pad;i<=ai+az_pad;++i){
        const auto it=cells_.find(key(i,j));if(it==cells_.end())continue;
        if(it->second.crowded)return Evidence::Unknown;
        for(const auto& ray:it->second.rays){
            const double dx=std::remainder(ray.az-a,2*pi)*ce,dy=ray.el-e,dist=dx*dx+dy*dy;
            // Cap the physical footprint too: a distant edge must not collect
            // angular support from surfaces many centimetres off the tested line.
            if(dist>neighbourhood*neighbourhood || dist*r*r>.045*.045)continue;
            nearest=std::min(nearest,dist);lo=std::min(lo,ray.r);hi=std::max(hi,ray.r);
            if(std::abs(dx)>.00035 && std::abs(dy)>.00035)
                quadrants|=1u<<((dx>0?1:0)+(dy>0?2:0));
            ++count;
        }
    }
    // Require an actual nearly co-linear return and samples surrounding the candidate.
    // A single beam, a one-sided edge or a large range step cannot vote for clearance.
    if(count<5 || quadrants!=15 || nearest*r*r>.011*.011)return Evidence::Unknown;
    if(hi<r-.10)return Evidence::Occluded;
    if(lo<=r+.12 || hi-lo>std::min(.30,.10+.05*lo))return Evidence::Unknown;
    return Evidence::Passes;
}

namespace {
constexpr double support_cell=.02;
constexpr std::int64_t support_window=3000000000;
// Each axis has 20 signed bits at 2 cm pitch, wider than the map's +/-8192 m domain.
std::uint64_t support_key(int x,int y,int z){
    constexpr std::uint64_t mask=(1u<<20)-1;
    return ((static_cast<std::uint64_t>(x)&mask)<<40) |
           ((static_cast<std::uint64_t>(y)&mask)<<20) | (static_cast<std::uint64_t>(z)&mask);
}
int cell_index(double x){return static_cast<int>(std::floor(x/support_cell));}
}

void RecentLidarReturns::update(std::int64_t stamp,Vec3 origin,const std::vector<Vec3>& returns){
    if(!frames_.empty() && stamp<=frames_.back().stamp)return;
    while(!frames_.empty() && stamp-frames_.front().stamp>support_window){
        const auto& old=frames_.front();
        for(auto cell:old.cells){
            const auto it=latest_.find(cell);
            if(it!=latest_.end() && it->second==old.stamp)latest_.erase(it);
        }
        frames_.pop_front();
    }
    // The 3 s clearing window holds at most 41 scans at the minimum accepted 75 ms interval.
    if(frames_.size()>=41 || returns.size()>24576){overflow_until_=stamp+support_window;return;}
    frames_.push_back({stamp,{}});
    auto& cells=frames_.back().cells;
    for(auto p:returns){
        const auto v=minus(p,origin);
        if(!(dot(v,v)<=6.2*6.2) || std::max({std::abs(p.x),std::abs(p.y),std::abs(p.z)})>=8200.)continue;
        const auto key=support_key(cell_index(p.x),cell_index(p.y),cell_index(p.z));
        auto& last=latest_[key];
        if(last!=stamp){last=stamp;cells.push_back(key);}
    }
}

bool RecentLidarReturns::near(Vec3 position) const{return latest_near(position)>0;}

std::int64_t RecentLidarReturns::latest_near(Vec3 position) const{
    if(frames_.empty() || frames_.back().stamp<=overflow_until_ || !std::isfinite(norm(position)))
        return std::numeric_limits<std::int64_t>::max();
    const auto x=cell_index(position.x),y=cell_index(position.y),z=cell_index(position.z);
    std::int64_t latest=0;
    // Retain endpoints within 25 mm of a 2 cm occupied cell, rather than vetoing
    // every point in the old 12 cm-wide neighbourhood. The index only protects;
    // it never rounds stored geometry or supplies free-space evidence.
    for(int i=x-2;i<=x+2;++i)for(int j=y-2;j<=y+2;++j)for(int k=z-2;k<=z+2;++k){
        const auto dx=std::max({i*support_cell-position.x,0.,position.x-(i+1)*support_cell});
        const auto dy=std::max({j*support_cell-position.y,0.,position.y-(j+1)*support_cell});
        const auto dz=std::max({k*support_cell-position.z,0.,position.z-(k+1)*support_cell});
        if(dx*dx+dy*dy+dz*dz>.025*.025)continue;
        const auto it=latest_.find(support_key(i,j,k));
        if(it!=latest_.end())latest=std::max(latest,it->second);
    }
    return latest;
}

namespace {
constexpr double free_cell=.02;
constexpr std::int64_t free_window_ns=3000000000LL;
struct GridCell {int x,y,z;};
GridCell grid(Vec3 p,double size){return {int(std::floor(p.x/size)),int(std::floor(p.y/size)),int(std::floor(p.z/size))};}
Vec3 center(GridCell c,double size){return {(c.x+.5)*size,(c.y+.5)*size,(c.z+.5)*size};}
std::uint64_t grid_key(GridCell c){return support_key(c.x,c.y,c.z);}
int floor_five(int a){return a>=0?a/5:(a-4)/5;}
GridCell coarse(GridCell c){return {floor_five(c.x),floor_five(c.y),floor_five(c.z)};}
unsigned local_index(GridCell c){const auto b=coarse(c);return unsigned(c.x-5*b.x+5*(c.y-5*b.y)+25*(c.z-5*b.z));}
// Walk actual ray segments through half-open map cells. Ties advance all tied
// axes: a zero-volume edge contact cannot be interpreted as traversed space.
template<class Visit>
void walk_ray(Vec3 origin,Vec3 unit,double first,double last,double size,Visit visit){
    if(!(first<last))return;
    const auto p=along(origin,unit,first+1e-8);
    auto c=grid(p,size);
    const double d[3]={unit.x,unit.y,unit.z},o[3]={origin.x,origin.y,origin.z};
    int v[3]={c.x,c.y,c.z},step[3];double next[3],delta[3];
    for(unsigned a=0;a<3;++a){
        step[a]=d[a]>0?1:-1;
        delta[a]=std::abs(d[a])>1e-12?size/std::abs(d[a]):1e30;
        next[a]=std::abs(d[a])>1e-12?((v[a]+(step[a]>0?1:0))*size-o[a])/d[a]:1e30;
    }
    double begin=first;
    for(unsigned iteration=0;begin<last && iteration<1200;++iteration){
        const double end=std::min({next[0],next[1],next[2],last});
        if(end-begin>1e-8)visit(GridCell{v[0],v[1],v[2]},begin,end);
        if(end>=last)break;
        for(unsigned a=0;a<3;++a)if(next[a]<=end+1e-9){v[a]+=step[a];next[a]+=delta[a];}
        begin=end;
    }
}
}

struct LidarSearch::Volume {
    struct Cell {
        std::int64_t first{},last{},retry{};
        std::uint8_t checked{},strict_first{},strict_last{},strict_frames{},frames{},quadrants{};
        bool queued{};
        // A 3 s window needs 188 distinct 16 ms ticks. Every eligible frame
        // is at least 75 ms apart. Use the upper edge of the first tick for
        // the time-span test so rounding cannot create a premature vote.
        std::uint8_t tick(std::int64_t stamp) const {return std::uint8_t(1+(stamp-first)/16000000);}
        bool strict_ready(std::int64_t stamp) const {
            return strict_frames>=3 && strict_last==tick(stamp) && stamp-first-16000000LL*strict_first>=200000000;
        }
    };
    static_assert(sizeof(Cell)==32,"Rigid-margin votes must fit in the original visibility cell");
    struct Group {
        std::int64_t first{},last{};
        std::uint16_t coverage{};
        std::array<Cell,8> children{};
    };
    struct DirectoryBlock {std::array<std::uint8_t,125> children{};};
    struct Pending {GridCell child;bool require_angles;std::int64_t first;};
    std::unordered_map<std::uint64_t,DirectoryBlock> directory;
    std::unordered_map<std::uint64_t,Group> groups;
    std::deque<Pending> pending;
    std::int64_t refreshed{},last_stamp{};

    static GridCell parent_of(GridCell child){
        return {half(child.x),half(child.y),half(child.z)};
    }
    static int half(int n){return n>=0?n/2:(n-1)/2;}
    static unsigned octant(GridCell child,GridCell parent){
        return unsigned(child.x-2*parent.x+2*(child.y-2*parent.y)+4*(child.z-2*parent.z));
    }
    void mark(GridCell child){
        const auto parent=parent_of(child);
        auto& mask=directory[grid_key(coarse(parent))].children[local_index(parent)];
        mask|=std::uint8_t(1u<<octant(child,parent));
    }
    void refresh(const Memory& mem,std::int64_t stamp){
        if(refreshed && stamp-refreshed<500000000)return;
        refreshed=stamp;directory.clear();
        std::uint32_t cursor=0;
        const auto half_extent=mem.block_half_extent();
        do {
            for(const auto position:mem.block_centres(cursor,200000)){
                const auto block=grid(position,.10);
                const auto occupied=mem.occupied_mask(block.x,block.y,block.z);
                if(occupied){
                    for(unsigned word=0;word<2;++word){
                        auto bits=(*occupied)[word];
                        while(bits){
                            const unsigned i=64*word+static_cast<unsigned>(__builtin_ctzll(bits));
                            mark({5*block.x+int(i%5),5*block.y+int((i/5)%5),5*block.z+int(i/25)});
                            bits&=bits-1;
                        }
                    }
                }else {
                    // A transformed anchor has a conservative map-aligned AABB.
                    const auto low=grid(minus(position,half_extent),free_cell);
                    const auto high=grid(along(position,half_extent,1),free_cell);
                    for(int x=low.x;x<=high.x;++x)for(int y=low.y;y<=high.y;++y)for(int z=low.z;z<=high.z;++z)
                        mark({x,y,z});
                }
            }
        }while(cursor);
        for(auto it=groups.begin();it!=groups.end();)
            if(stamp-it->second.last>free_window_ns)it=groups.erase(it);else ++it;
    }

    void rays(const std::vector<Vec3>& returns,Vec3 origin,const std::vector<LidarCapsule>& mask,
              std::int64_t stamp,VisibilityCounts& counts,const std::vector<LidarCapsule>& fringe,const LidarVisibility* indexed){
        if(!std::isfinite(norm(origin)) || norm(origin)>15000.)return;
        for(const auto endpoint:returns){
            auto unit=minus(endpoint,origin);const auto range=norm(unit);
            if(!std::isfinite(range) || range<=near_limit+.14)continue;
            if(body_shadows(origin,endpoint,mask)){++counts.body_rays;continue;}
            const bool edge=indexed && body_shadows(origin,endpoint,fringe);
            unit={unit.x/range,unit.y/range,unit.z/range};
            const double direction[3]={unit.x,unit.y,unit.z},source[3]={origin.x,origin.y,origin.z};
            unsigned axis=0;
            if(std::abs(unit.y)>std::abs(direction[axis]))axis=1;
            if(std::abs(unit.z)>std::abs(direction[axis]))axis=2;
            const unsigned a=(axis+1)%3,b=(axis+2)%3;
            walk_ray(origin,unit,near_limit,std::min(far_limit,range-.14),.20,[&](GridCell coarse_id,double enter,double leave){
                const auto block=directory.find(grid_key(coarse_id));
                if(block==directory.end())return;
                walk_ray(origin,unit,enter,leave,.04,[&](GridCell parent,double low,double high){
                    const auto occupied=block->second.children[local_index(parent)];
                    if(!occupied)return;
                    auto& group=groups[grid_key(parent)];
                    if(!group.first || stamp-group.first>free_window_ns) {
                        group.first=stamp;
                        group.coverage=0;
                    }
                    group.last=stamp;
                    const auto pc=center(parent,.04);
                    const double middle[3]={pc.x,pc.y,pc.z};
                    const double mid_t=(middle[axis]-source[axis])/direction[axis];
                    if(mid_t>=low && mid_t<=high){
                        const double da=source[a]+mid_t*direction[a]-middle[a],db=source[b]+mid_t*direction[b]-middle[b];
                        if(std::abs(da)>.003 && std::abs(db)>.003)
                            group.coverage|=std::uint16_t(1u<<(4*axis+(da>0?1:0)+(db>0?2:0)));
                    }
                    // Sample both child central planes along the dominant direction.
                    // Every participating 2 cm cell has its own measured crossings.
                    for(const double offset:{-.01,.01}){
                        const double t=mid_t+offset/direction[axis];
                        if(t<low || t>=high)continue;
                        const auto child=grid(along(origin,unit,t),free_cell);
                        if(child.x< 2*parent.x || child.x>2*parent.x+1 || child.y<2*parent.y || child.y>2*parent.y+1 || child.z<2*parent.z || child.z>2*parent.z+1)continue;
                        const auto index=octant(child,parent);
                        if(index>=8 || !(occupied&(1u<<index)))continue;
                        auto& state=group.children[index];
                        if(stamp<state.retry)continue;
                        if(!state.first || stamp-state.first>free_window_ns)state={};
                        if(!state.first)state.first=stamp;
                        if(state.last!=stamp){state.last=stamp;if(state.frames<255)++state.frames;}
                        const auto cc=center(child,free_cell);
                        if(edge && state.checked!=state.tick(stamp)){
                            state.checked=state.tick(stamp);
                            if(indexed->classify(cc)==Evidence::Passes){
                                if(!state.strict_first)state.strict_first=state.checked;
                                state.strict_last=state.checked;
                                if(state.strict_frames<255)++state.strict_frames;
                            }
                        }
                        const double coords[3]={cc.x,cc.y,cc.z};
                        const double ca=source[a]+t*direction[a]-coords[a], cb=source[b]+t*direction[b]-coords[b];
                        if(std::abs(ca)>.001 && std::abs(cb)>.001)
                            state.quadrants|=std::uint8_t(1u<<((ca>0?1:0)+(cb>0?2:0)));
                        ++counts.ray_cells;
                        const bool covered=((group.coverage>>(4*axis))&15)==15;
                        const bool edge_ready=!edge || state.strict_ready(stamp);
                        const bool spatial_coverage=covered && __builtin_popcount(state.quadrants)>=2;
                        // The rigid margin already requires four measured angular quadrants in
                        // each qualifying scan. Its neighbours behind the rigid housing may be unobservable.
                        if(edge_ready && (edge || spatial_coverage) && state.frames>=3 && stamp-state.first>=200000000 && !state.queued && pending.size()<65536){
                            state.queued=true;pending.push_back({child,!spatial_coverage,state.first});++counts.covered_cells;
                        }
                    }
                });
            });
        }
    }
};

LidarSearch::LidarSearch():volume_(std::make_unique<Volume>()){}
LidarSearch::~LidarSearch()=default;
void LidarSearch::reset(){volume_=std::make_unique<Volume>();}

void LidarSearch::scan(Memory& mem,const LidarVisibility& view,const RecentLidarReturns& recent,Vec3 origin,
        const std::vector<LidarCapsule>& mask,const std::deque<PointId>& requested,
        std::int64_t stamp,bool allow_pass,unsigned work,bool prioritize_changes){
    auto& v=*volume_;
    if(stamp<=v.last_stamp)return;
    if(!allow_pass || (v.last_stamp && stamp-v.last_stamp>325000000)){v.groups.clear();v.pending.clear();}
    v.last_stamp=stamp;
    // Requested individual IDs retain the strict original classifier. Automatic
    // cleanup discovers spatial cells directly and does not depend on slot age.
    for(auto id:requested)if(const auto p=mem.locate(id)){
        auto e=view.classify(p->position);
        if(e==Evidence::Passes && (!allow_pass || recent.near(p->position)||body_shadows(origin,p->position,mask)))e=Evidence::Unknown;
        if(e==Evidence::Occluded)++counts_.occluded;
        else if(e==Evidence::Passes)++counts_.passed;
        else ++counts_.unknown;
        if(e!=Evidence::Unknown){
            if(mem.observe(id,stamp,e) && !mem.locate(id))++counts_.cleared;
        }
    }
    if(!allow_pass || !prioritize_changes)return; // Explicit replay control for the new spatial path.
    v.refresh(mem,stamp);
    // Arms, hands and rigid inner envelopes veto every crossing. The outer
    // rigid-body timing margin additionally requires independent measuring
    // directions around the same 2 cm cell in three distinct source scans.
    auto guard=mask;
    std::vector<LidarCapsule> fringe;
    for(auto& cap:guard)if(cap.rigid_guard_radius>0 && cap.rigid_guard_radius<cap.radius){
        fringe.push_back(cap);
        cap.radius=cap.rigid_guard_radius;
    }
    const auto* indexed=fringe.empty()?nullptr:&view;
    if(indexed)indexed->prepare_directions();
    v.rays(view.returns(),origin,guard,stamp,counts_,fringe,indexed);
    const auto available=std::min<std::size_t>(v.pending.size(),work);
    for(std::size_t i=0;i<available;++i){
        const auto item=v.pending.front();v.pending.pop_front();
        const auto parent=v.parent_of(item.child);
        const auto group=v.groups.find(grid_key(parent));
        if(group==v.groups.end())continue;
        auto& cell=group->second.children[v.octant(item.child,parent)];
        if(item.first!=cell.first)continue;
        cell.queued=false;
        if(stamp-cell.first>free_window_ns || cell.last!=stamp)continue;
        const auto points=mem.cube_points(center(item.child,free_cell),free_cell);
        ++counts_.cell_queries;counts_.cell_points+=points.size();
        bool awaiting_angles=false;
        for(const auto& p:points){
            if(p.last_direct_ns>=cell.first || recent.latest_near(p.position)>=cell.first || body_shadows(origin,p.position,guard))continue;
            if(indexed && (item.require_angles || body_shadows(origin,p.position,fringe)) &&
                    (!cell.strict_ready(stamp) ||
                     indexed->classify(p.position)!=Evidence::Passes)){awaiting_angles=true;continue;}
            ++counts_.passed;
            if(mem.observe_confirmed_free(p.id,cell.first,cell.last,cell.frames))++counts_.cleared;
        }
        // Empty free cells and protected surfaces are revisited with newly
        // measured coverage. Reusing a completed mask cannot create new votes.
        // Sparse scan patterns visit different parts of a cell each frame. Keep
        // qualified, unexpired evidence for points awaiting exact angular support.
        if(awaiting_angles){cell.retry=stamp+75000000;continue;}
        cell={};cell.retry=stamp+(points.empty()?3000000000LL:400000000LL);
    }
}
}
