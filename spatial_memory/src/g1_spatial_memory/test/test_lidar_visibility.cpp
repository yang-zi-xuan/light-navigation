#include "g1_spatial_memory/lidar_visibility.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace g1_spatial_memory;

int main(){
    const Vec3 origin{},target{2,0,0};
    auto patch=[](double d){
        return std::vector<Vec3>{{d,0,0},{d,.004*d,.004*d},{d,.004*d,-.004*d},
                                 {d,-.004*d,.004*d},{d,-.004*d,-.004*d}};
    };
    assert(LidarVisibility(origin,patch(2)).classify(target)==Evidence::Unknown);
    assert(LidarVisibility(origin,patch(3)).classify(target)==Evidence::Passes);
    assert(LidarVisibility(origin,patch(1.1)).classify(target)==Evidence::Occluded);
    assert(LidarVisibility(origin,{}).classify(target)==Evidence::Unknown);
    assert(LidarVisibility(origin,{{4,0,0}}).classify(target)==Evidence::Unknown);
    auto edge=patch(3);edge.push_back({1,.004,.002});assert(LidarVisibility(origin,edge).classify(target)==Evidence::Unknown);
    auto one_sided=patch(3);one_sided.erase(one_sided.begin()+2);assert(LidarVisibility(origin,one_sided).classify(target)==Evidence::Unknown);
    assert(LidarVisibility(origin,patch(3)).classify({1.,0,0})==Evidence::Passes);
    auto crowded=patch(3);crowded.insert(crowded.end(),25,target);
    assert(LidarVisibility(origin,crowded).classify(target)==Evidence::Unknown);
    // Surface support may span neighbouring cells. Only the central measured ray
    // can certify millimetre-scale lateral proximity; expanding the search cannot.
    const auto surround=[](double d,double a,double central_slope=0.){
        return std::vector<Vec3>{{d,central_slope*d,0},{d,a*d,a*d},{d,a*d,-a*d},
                                 {d,-a*d,a*d},{d,-a*d,-a*d}};
    };
    const Vec3 near_point{1.5,0,0};
    assert(LidarVisibility(origin,surround(2.,.005)).classify(near_point)==Evidence::Passes);
    assert(LidarVisibility(origin,surround(2.,.005)).classify({.399,0,0})==Evidence::Unknown);
    assert(LidarVisibility(origin,surround(2.,.005)).classify({.40,0,0})==Evidence::Passes);
    assert(LidarVisibility(origin,surround(2.,.016,.0111/1.5)).classify(near_point)==Evidence::Unknown);
    assert(LidarVisibility(origin,surround(2.,.016,.0109/1.5)).classify(near_point)==Evidence::Passes);
    assert(LidarVisibility(origin,surround(2.,.023)).classify(near_point)==Evidence::Unknown);
    assert(LidarVisibility(origin,surround(1.619,.005)).classify(near_point)==Evidence::Unknown);
    assert(LidarVisibility(origin,surround(1.399,.005)).classify(near_point)==Evidence::Occluded);
    auto mixed=surround(2.,.005);mixed[1]={2.5,.0125,.0125};
    assert(LidarVisibility(origin,mixed).classify(near_point)==Evidence::Unknown);
    assert(LidarVisibility(origin,surround(6.4,.005)).classify({6.,0,0})==Evidence::Passes);
    assert(LidarVisibility(origin,surround(6.4,.005)).classify({6.001,0,0})==Evidence::Unknown);
    auto seam=surround(3.,.005);for(auto& v:seam){v.x=-v.x;v.y=-v.y;}
    assert(LidarVisibility(origin,seam).classify({-2.,-.00001,0})==Evidence::Passes);
    assert(body_shadows(origin,target,{}));
    assert(body_shadows(origin,target,{{{.4,0,0},{.5,0,.1},.2,false}}));
    assert(!body_shadows(origin,target,{{{0,-1,0},{0,-1,.2},.1,false}}));
    std::array<ScanPose,3> poses{ScanPose{{},{0,0,0,1}},ScanPose{{},{0,0,0,1}},ScanPose{{},{0,0,0,1}}};
    assert(slow_scan(poses));poses[1].xyz.x=.02;assert(!slow_scan(poses));
    poses[1].xyz.x=0;poses[1].xyzw={0.,0.,std::sin(.02),std::cos(.02)};assert(slow_scan(poses));
    poses[1].xyzw[3]=.3;assert(!slow_scan(poses));

    Config cfg;cfg.capacity=16;Memory m(cfg);const std::int64_t t=1000000000;
    assert(m.begin_frame(t,origin));const auto id=*m.insert(target);
    auto frame=[&](int i,double range){
        const auto stamp=t+i*100000000;assert(m.begin_frame(stamp,origin));
        const auto e=LidarVisibility(origin,patch(range)).classify(target);
        if(e!=Evidence::Unknown)assert(m.observe(id,stamp,e));
    };
    frame(1,3);frame(2,3);frame(3,1);assert(m.locate(id)->last_direct_ns==t);
    frame(4,3);frame(5,3);assert(m.locate(id));frame(6,3);
    assert(!m.locate(id)&&m.stats().cleared==1&&m.history(id).back().reason==EndReason::Cleared);
    assert(accepted_lidar_interval(200000000) && accepted_lidar_interval(300000000));
    assert(!accepted_lidar_interval(70000000) && !accepted_lidar_interval(400000000));
    RecentLidarReturns recent;
    recent.update(t,origin,{target});
    recent.update(t+1400000000,origin,patch(3.));
    assert(recent.near({2,.026,.026}) && !recent.near({2,.20,.20}));
    recent.update(t+3100000000LL,origin,patch(3.));
    assert(!recent.near(target));

    // One target placed late among 2,000 static slots must be discovered online
    // and tracked to its own end event without any client requesting the point.
    Config online_cfg;online_cfg.capacity=4096;
    Memory online(online_cfg);assert(online.begin_frame(t,origin));
    for(unsigned i=0;i<2000;++i)assert(online.insert({.05+(i%100)*.015,.6+(i/100)*.015,.3}));
    const Vec3 child{2.01,.01,.01};
    const auto stale=*online.insert(child);
    LidarSearch search;
    const std::vector<LidarCapsule> clear_mask={{{0,-1,0},{0,-1,.2},.1,false}};
    std::vector<Vec3> background;
    for(double y:{.005,.015,.025,.035})for(double z:{.005,.015,.025,.035})
        background.push_back({3.,3*y/2.01,3*z/2.01});
    const LidarVisibility view(origin,background);
    for(unsigned i=1;i<90 && online.locate(stale);++i){
        const auto stamp=t+i*200000000LL;
        assert(online.begin_frame(stamp,origin));
        recent.update(stamp,origin,background);
        search.scan(online,view,recent,origin,clear_mask,{},stamp,true,64);
    }
    assert(!online.locate(stale) && online.stats().cleared==1);
    assert(online.history(stale).back().reason==EndReason::Cleared);
    // Hard body intersections veto clearance even with complete contradictory
    // returns. A rigid outer margin additionally needs surrounding background
    // observations in three different frames and a current exact-point check.
    auto rigid_trial=[&](double rigid_radius,const std::vector<Vec3>& echoes,unsigned frames){
        Memory scene(online_cfg);assert(scene.begin_frame(t,origin));
        auto candidate=*scene.insert(child);
        LidarSearch local;RecentLidarReturns hits;
        std::vector<LidarCapsule> body={{{.6,.11,-.1},{.6,.11,.2},.13,false,rigid_radius}};
        for(unsigned i=1;i<=frames;++i){
            auto stamp=t+i*100000000LL;assert(scene.begin_frame(stamp,origin));
            hits.update(stamp,origin,echoes);
            local.scan(scene,LidarVisibility(origin,echoes,false),hits,origin,body,{},stamp,true,128);
        }
        return bool(scene.locate(candidate));
    };
    std::vector<Vec3> wrapped;
    for(int a=-4;a<=5;++a)for(int b=-4;b<=5;++b)
        wrapped.push_back({3,3*(.01+a*.005)/2.01,3*(.01+b*.005)/2.01});
    assert(rigid_trial(.12,wrapped,14)); // Inside the swept rigid core.
    assert(rigid_trial(0.,wrapped,14)); // A moving limb keeps its entire 13 cm envelope.
    assert(rigid_trial(.095,wrapped,2));
    assert(rigid_trial(.095,{wrapped[0]},14));
    auto direct=wrapped;direct.push_back(child);
    assert(rigid_trial(.095,direct,14)); // Direct return in front of the background.
    assert(!rigid_trial(.095,wrapped,14)); // Only the rigid timing margin intersects.
    // A broad, single-frame depth step may nominate a region. One scan alone
    // cannot retire any ID, even when every measured ray moves behind it.
    Config hint_cfg;hint_cfg.capacity=256;
    Memory hints(hint_cfg);assert(hints.begin_frame(t,origin));
    std::vector<Vec3> before,after;
    for(int y=-6;y<=6;++y)for(int z=0;z<=9;++z){
        const Vec3 p{1.,y*.028,z*.028+.05};
        before.push_back(p);after.push_back({3,3*p.y,3*p.z});
        assert(hints.insert(p));
    }
    LidarSearch hint_search;RecentLidarReturns hint_recent;
    hint_recent.update(t,origin,before);
    hint_search.scan(hints,LidarVisibility(origin,before),hint_recent,origin,clear_mask,{},t,true,64);
    const auto later=t+200000000;
    assert(hints.update_pose(later,origin));hint_recent.update(later,origin,after);
    hint_search.scan(hints,LidarVisibility(origin,after),hint_recent,origin,clear_mask,{},later,true,64);
    assert(hint_search.counts().ray_cells>0 && hints.stats().cleared==0);
    std::cout<<"LiDAR visibility geometry and real Memory voting passed\n";
}
