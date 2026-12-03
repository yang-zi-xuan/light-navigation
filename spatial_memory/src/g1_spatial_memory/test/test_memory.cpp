#include "g1_spatial_memory/memory.hpp"

#include <chrono>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace g1_spatial_memory;

namespace {
constexpr std::int64_t sec=1000000000LL;
constexpr std::int64_t ms=1000000LL;

void require(bool pass,const char* message) {
    if (!pass) throw std::runtime_error(message);
}
Config config(unsigned capacity) {
    Config c;
    c.capacity=capacity;
    c.history_limit=16;
    return c;
}
PointId add(Memory& m,Vec3 p,unsigned surface=0) {
    auto id=m.insert(p,surface);
    if(!id) {
        std::ostringstream reason;
        reason<<"expected admission at "<<p.x<<","<<p.y<<","<<p.z<<" frame "<<m.stats().frame_ns;
        throw std::runtime_error(reason.str());
    }
    return *id;
}
bool same(PointId a,PointId b) {return a.session==b.session && a.value==b.value;}
bool alive(const Memory& m,PointId id) {return m.locate(id).has_value();}

void coordinates_and_frames() {
    Memory m(config(80));
    require(!m.insert({0,0,0}),"admission before frame");
    require(m.begin_frame(sec,{}),"initial frame");
    auto ref=add(m,{0.0021,0.005,0.003});
    require(same(ref,add(m,{0.0021,0.005,0.003})),"same measurement changed ID");
    require(m.locate(ref)->support_frames==1,"same frame counted twice");
    for (int i=1;i<20;++i) add(m,{0.0021+i*0.0001,0.005,0.003});
    require(!m.insert({0.0099,0.005,0.003}),"21st point in one aligned bucket");
    auto neg=add(m,{-0.0001,0.005,0.003});
    require(m.stats().points==21 && m.stats().buckets==2,"negative floor / density accounting");
    require(std::abs(m.locate(ref)->position.x-0.0021)<1e-8,"returned a bin centre");
    require(!m.insert({4.00001,0,0}),"range admission");
    require(!m.insert({std::numeric_limits<double>::quiet_NaN(),0,0}),"nonfinite admission");
    require(!m.begin_frame(sec,{}),"duplicate source frame");
    require(!m.insert({0.02,0,0}),"insertion after rejected frame");
    require(m.begin_frame(sec+ms,{}),"next frame");
    add(m,{0.0021,0.005,0.003});
    require(m.locate(ref)->support_frames==2,"next direct observation did not corroborate");
    require(!m.update_pose(sec,{}),"out-of-order pose");
    require(!m.insert({0.02,0,0}),"stale pose did not disable insertion");
    auto clipped=m.region({0.002,0.005,0.003},{0.02,0.01,0.01},7);
    require(clipped.points.size()==7 && clipped.truncated,"region output bounded");
    auto local=m.region({-0.0001,0.005,0.003},{0.00001,0.00001,0.00001},4);
    require(local.points.size()==1 && same(local.points[0].id,neg) && !local.truncated,"exact XYZ crop");
    auto no_items=m.region({},{100,100,100},0);
    require(no_items.points.empty() && no_items.truncated,"zero-limit match");
    require(m.region({},{-1,1,1},1).points.empty(),"invalid extent");
    std::uint32_t cursor=0;
    std::set<std::uint64_t> seen;
    for (int batch=0;batch<3;++batch)
        for (const auto& point:m.sample(cursor,17)) seen.insert(point.id.value);
    require(seen.size()==21,"rotating sample lost IDs");
    const auto session=m.stats().session;
    m.reset();
    require(!alive(m,ref) && m.stats().points==0 && session!=m.stats().session,"session reset");
    require(m.begin_frame(1,{}),"clock rewind after explicit reset");
}

void delayed_native_batch() {
    Memory m(config(32));
    require(m.begin_frame(sec,{}),"first frame");
    const auto id=add(m,{1,0,0});
    const auto t1=sec+100*ms, t2=sec+200*ms;
    require(m.update_pose(t1,{.1,0,0}) && m.update_pose(t2,{.2,0,0}),"source poses");
    require(m.observe(id,t2,Evidence::Occluded),"later occlusion");
    require(m.begin_lagged_frame(t1,{.1,0,0}),"confirmed late batch rejected");
    require(!m.insert({4.15,0,0}) && !m.insert({-3.85,0,0}),"late range decision lost an endpoint");
    require(same(id,add(m,{1,0,0})),"late exact source did not match");
    const auto result=m.locate(id).value();
    require(result.evidence_ns==t2 && result.visibility==Evidence::Occluded &&
            result.last_direct_ns==t1 && m.stats().pose_ns==t2,"late batch rewound state");
    require(!m.begin_lagged_frame(t1,{.1,0,0}),"duplicate late frame");
    require(m.update_pose(t2+300*ms,{.2,0,0}) && !m.begin_lagged_frame(t2,{.2,0,0}),"old batch");
    m.interrupt_pose_continuity();
    require(m.update_pose(t2+310*ms,{.2,0,0}) &&
            !m.begin_lagged_frame(t2+300*ms,{.2,0,0}),"late batch crossed tracking loss");
    Memory cleared(config(32));
    require(cleared.begin_frame(sec,{}),"clear frame");
    const auto old=add(cleared,{1,0,0});
    for(int i=1;i<=3;++i){
        const auto stamp=sec+i*110*ms;
        require(cleared.update_pose(stamp,{}) && cleared.observe(old,stamp,Evidence::Passes),"clear passage");
    }
    require(!alive(cleared,old) && !cleared.begin_lagged_frame(sec+220*ms,{}),"late batch resurrected a cleared ID");
}

void capacity_and_history() {
    Memory m(config(3));
    require(m.begin_frame(sec,{}),"frame");
    auto unique=add(m,{0.001,0,0},10);
    auto patch=add(m,{0.002,0,0},20);
    auto donor=add(m,{0.004,0,0},20);
    auto fresh=add(m,{0.02,0,0},10);
    require(alive(m,unique) && alive(m,patch) && alive(m,fresh) && !alive(m,donor),"borrowed independent support");
    require(!same(donor,fresh),"slot reuse resurrected an ID");
    auto event=m.history(donor);
    require(event.size()==1 && event[0].reason==EndReason::CapacityReplaced,"replacement event");
    require(!m.insert({0.03,0,0}),"unverified donor replacement");
    require(!m.observe(donor,sec,Evidence::Hit),"reused ID accepted");
    Memory conservative(config(2));
    require(conservative.begin_frame(sec,{}),"frame");
    add(conservative,{0.003,0,0});
    add(conservative,{0.004,0,0});
    require(!conservative.insert({0.02,0,0}),"unlabelled points donated");
}

void visibility() {
    Memory m(config(4));
    require(m.begin_frame(sec,{}),"frame");
    auto id=add(m,{});
    auto verdict=[&](int t,Evidence e) {
        require(m.update_pose(sec+t*ms,{}),"evidence pose");
        return m.observe(id,sec+t*ms,e);
    };
    require(!verdict(0,Evidence::Passes),"current hit lost");
    require(!m.observe(id,sec+10*ms,Evidence::Occluded),"future evidence");
    require(!verdict(10,Evidence::Unknown),"unknown changed state");
    require(verdict(100,Evidence::Passes) && !verdict(100,Evidence::Passes),"duplicate ray counted");
    require(verdict(200,Evidence::Passes) && verdict(300,Evidence::Occluded),"visibility sequence");
    require(m.locate(id)->last_direct_ns==sec && m.locate(id)->visibility==Evidence::Occluded,"shadow refreshed direct support");
    require(verdict(400,Evidence::Passes) && verdict(500,Evidence::Passes) && alive(m,id),"shadow credited as pass");
    require(verdict(1100,Evidence::Passes) && alive(m,id),"time gap accumulated");
    require(verdict(1110,Evidence::Passes) && verdict(1120,Evidence::Passes) && alive(m,id),"short span erased");
    require(verdict(1120,Evidence::Hit) && alive(m,id),"hit precedence");
    require(verdict(1200,Evidence::Passes) && verdict(1300,Evidence::Passes) && alive(m,id),"two votes erased");
    require(verdict(1400,Evidence::Passes) && !alive(m,id),"three passes spanning 200 ms");
    auto h=m.history(id);
    require(h.size()==1 && h[0].stamp_ns==sec+1400*ms && h[0].reason==EndReason::Cleared,"clear event");
    require(m.begin_frame(sec+1400*ms,{}),"reuse frame");
    auto new_id=add(m,{});
    require(!same(id,new_id) && !alive(m,id),"stale cleared ID");
    require(m.history(new_id).empty(),"mixed generation histories");
}

void unlabelled_coverage_reserve() {
    auto cfg=config(16);cfg.coverage_reserve_fraction=.125;
    Memory m(cfg); // 2 slots reserved for first observations of new centimetre buckets.
    require(m.begin_frame(sec,{}),"frame");
    auto first=add(m,{0.001,0,0});
    for (int i=1;i<14;++i) add(m,{0.001+i*0.0001,0,0});
    require(!m.insert({0.0085,0,0}) && m.stats().coverage_reserve_rejected==1,"reserve admitted extra detail");
    require(m.begin_frame(sec+ms,{}),"second frame");
    require(same(first,add(m,{0.001,0,0})) && m.locate(first)->support_frames==2,"reserve blocked direct support");
    add(m,{0.022,0,0});
    require(!m.insert({0.023,0,0}),"new bucket captured all reserved slots");
    add(m,{0.033,0,0});
    require(m.stats().points==16 && m.stats().buckets==3,"reserve did not protect coverage");
    require(m.insert({0.043,0,0}).has_value() && m.stats().new_bucket_replaced==1 &&
            m.stats().buckets==4 && alive(m,first),"full unlabelled map stopped accepting new cells");
    m.reset();
    require(m.stats().coverage_reserve_slots==2 && !m.stats().coverage_reserve_rejected,"reserve not reset");
}

void range_retention() {
    auto cfg=config(20);
    cfg.max_pose_gap_ns=30*sec;
    Memory m(cfg);
    require(m.begin_frame(sec,{}),"start");
    auto id=add(m,{});
    // The interpolated trajectory crosses 4 m at t=7 s. Update exactly at and below expiry.
    require(m.update_pose(8*sec,{14./3.,0,0}),"move");
    require(m.update_pose(17*sec-1,{14./3.,0,0}) && alive(m,id),"early range expiration");
    require(m.update_pose(17*sec,{14./3.,0,0}) && !alive(m,id),"missed exact 10 s deadline");
    require(m.history(id).at(0).reason==EndReason::OutsideTimeout,"range reason");

    Memory cross(cfg);
    require(cross.begin_frame(sec,{}),"start");
    auto c=add(cross,{});
    require(cross.update_pose(8*sec,{14./3.,0,0}),"move");
    require(cross.update_pose(16*sec,{14./3.,0,0}),"hold");
    require(cross.update_pose(18*sec,{-14./3.,0,0}) && alive(cross,c),"crossing through cylinder inherited old duration");
    require(cross.update_pose(27*sec,{-14./3.,0,0}) && alive(cross,c),"fresh outside interval expired early");
    require(cross.update_pose(28*sec,{-14./3.,0,0}) && !alive(cross,c),"second exit missing");

    Memory interrupted(cfg);
    require(interrupted.begin_frame(sec,{}),"start");
    auto i=add(interrupted,{});
    require(interrupted.update_pose(8*sec,{14./3.,0,0}),"move");
    require(interrupted.update_pose(50*sec,{14./3.,0,0}) && alive(interrupted,i),"gap borrowed unobserved time");
    require(interrupted.update_pose(60*sec-1,{14./3.,0,0}) && alive(interrupted,i),"gap failed to restart timer");
    require(interrupted.update_pose(60*sec,{14./3.,0,0}) && !alive(interrupted,i) &&
            interrupted.stats().pose_gaps==1,"post-gap expiry");

    Memory invalid_tracking(cfg);
    require(invalid_tracking.begin_frame(sec,{}),"start");
    auto interrupted_id=add(invalid_tracking,{});
    require(invalid_tracking.update_pose(8*sec,{14./3.,0,0}),"leave range");
    invalid_tracking.interrupt_pose_continuity();
    require(invalid_tracking.update_pose(9*sec,{14./3.,0,0}) &&
            invalid_tracking.update_pose(17*sec,{14./3.,0,0}) && alive(invalid_tracking,interrupted_id),
            "explicit tracking loss inherited previous outside time");
    require(invalid_tracking.update_pose(19*sec,{14./3.,0,0}) && !alive(invalid_tracking,interrupted_id),
            "tracking recovery did not restart time");

    Memory boundary(cfg);
    require(boundary.begin_frame(sec,{}),"start");
    auto b=add(boundary,{});
    require(boundary.update_pose(2*sec,{4,0,0}) && boundary.update_pose(25*sec,{4,0,0}) &&
            alive(boundary,b),"exact boundary treated as outside");

    Memory edge(cfg);
    require(edge.begin_frame(sec,{}),"edge timer setup");
    auto e=add(edge,{.0031,0,0});
    require(edge.update_pose(2*sec,{4.0036,0,0}) && edge.update_pose(11*sec,{4.0036,0,0}) &&
            edge.update_pose(11*sec+100*ms,{4.0029,0,0}) &&
            edge.update_pose(11*sec+200*ms,{4.0037,0,0}),"sub-millimetre edge excursion");
    require(edge.update_pose(18*sec,{4.0037,0,0}) && alive(edge,e),
            "boundary shortcut missed the sub-millimetre re-entry");
    require(edge.update_pose(22*sec,{4.0037,0,0}) && !alive(edge,e),
            "boundary shortcut skipped a due expiry");

    Memory late_reentry(cfg);
    require(late_reentry.begin_frame(sec,{}),"start");
    auto old=add(late_reentry,{});
    require(late_reentry.update_pose(8*sec,{14./3.,0,0}) &&
            late_reentry.update_pose(16*sec,{14./3.,0,0}),"move and hold");
    require(late_reentry.update_pose(24*sec,{2,0,0}) && !alive(late_reentry,old),
            "expiry before intermediate re-entry ignored");
}

void geometry_replacement() {
    auto cfg=config(4);
    cfg.bucket_limit=4;
    cfg.coverage_neighbour_donors=false; // Exercise the explicit legacy geometry policy.
    Memory m(cfg);
    require(m.begin_frame(sec,{}),"start");
    auto anchor=add(m,{.001,.001,.001});
    auto middle=add(m,{.0014,.001,.001});
    auto edge=add(m,{.0031,.001,.001});
    auto other=add(m,{.007,.001,.001});
    require(m.begin_frame(sec+ms,{}),"next frame");
    // Only middle has an older subcell anchor and can be removed without shrinking bounds.
    auto novel=add(m,{.001,.008,.001});
    require(alive(m,anchor) && !alive(m,middle) && alive(m,edge) && alive(m,other) && alive(m,novel),
            "local redistribution chose a protected point");
    require(m.history(middle).at(0).reason==EndReason::CapacityReplaced &&
            m.locate(anchor)->last_direct_ns==sec && m.stats().local_detail_replaced==1,
            "capacity change misreported as a measurement or free-space evidence");
    require(!m.insert({.00245,.001,.001}),"churned an already represented subcell");
    require(m.begin_frame(sec+2*ms,{}),"third frame");
    require(!m.insert({.009,.009,.009}),"merged an independent unlabelled detail across subcell or distance");
    auto legacy=config(3);legacy.coverage_neighbour_donors=false;
    Memory renewal(legacy);
    require(renewal.begin_frame(sec,{}),"first frame");
    auto fixed=add(renewal,{.001,0,0});
    auto was=add(renewal,{.0013,0,0});
    auto extent=add(renewal,{.0018,0,0});
    require(renewal.begin_frame(sec+900*ms,{}),"young frame");
    require(!renewal.insert({.00135,0,0}),"early renewal");
    require(renewal.begin_frame(2*sec,{}),"new return");
    auto measured=add(renewal,{.00135,0,0});
    require(renewal.stats().measurement_renewed==1 && !alive(renewal,was) &&
            alive(renewal,extent) && !same(was,measured) && renewal.locate(fixed)->last_direct_ns==sec &&
            renewal.locate(measured)->first_ns==2*sec && renewal.locate(measured)->support_frames==1 &&
            std::abs(renewal.locate(measured)->position.x-.00135)<1e-9 &&
            renewal.history(was).at(0).reason==EndReason::CapacityReplaced,
            "nearby return teleported or inherited historical evidence");
    cfg.bucket_limit=21;
    bool invalid=false;
    try {Memory bad(cfg);} catch (const std::invalid_argument&) {invalid=true;}
    require(invalid,"accepted bucket limit above 20");
    for (const auto protected_state:{Evidence::Hit,Evidence::Occluded,Evidence::Passes}) {
        Memory safe(legacy);require(safe.begin_frame(sec,{}),"start");
        auto a=add(safe,{.001,.001,.001});
        auto d=add(safe,{.0013,.001,.001});
        auto b=add(safe,{.0016,.001,.001});
        require(safe.begin_frame(sec+ms,{}),"next frame");
        require(safe.observe(d,sec+ms,protected_state),"update protection");
        require(safe.begin_frame(sec+2*ms,{}),"third frame");
        require(!safe.insert({.021,.001,.001}) && alive(safe,a) && alive(safe,b) && alive(safe,d),
                "borrowed an extremum, confirmed, contradicted or occluded point");
    }
}

void slot_delta_cursor() {
    Memory map(config(300));
    require(map.begin_frame(sec,{}),"initial delta frame");
    const auto a=add(map,{.1,0,.4}), b=add(map,{.2,0,.4});
    const auto base=map.delta_head();
    add(map,{.25,0,.4});
    require(map.begin_frame(2*sec,{}),"advance delta frame");
    require(map.observe_confirmed_free(a,sec+100*ms,sec+500*ms,3),"remove first slot");
    std::vector<std::uint32_t> indices;
    std::vector<std::uint16_t> offsets;
    std::vector<float> xyz;
    std::uint64_t next{};
    require(std::string(map.read_delta(base,8,next,indices,xyz))=="ok" && next==base+2 &&
            indices==std::vector<std::uint32_t>({0x80000000u,2u}) && xyz[3]==.25f,"sparse delta deletion");
    require(map.read_chunk(0,xyz,&offsets) && offsets==std::vector<std::uint16_t>({1,2}),"chunk hole changed slot addresses");
    const auto reused=add(map,{.3,0,.4});
    require(static_cast<std::uint32_t>(reused.value)==0 && static_cast<std::uint32_t>(b.value)==1,"fixture slot reuse");
    require(std::string(map.read_delta(base,8,next,indices,xyz))=="ok" && indices==std::vector<std::uint32_t>({0,2}) &&
            xyz[0]==.3f,"reused slot must carry latest absolute XYZ");
    auto cycle=reused;
    for(unsigned k=0;k<160;++k) {
        const auto stamp=(3+k)*sec;
        require(map.begin_frame(stamp,{}),"advance cursor window");
        require(map.observe_confirmed_free(cycle,stamp-500*ms,stamp,3),"invalidate old slot");
        cycle=add(map,{.31,.2,.5});
    }
    require(std::string(map.read_delta(base,1,next,indices,xyz))=="history_gap","old cursor escaped log floor");
    require(std::string(map.read_delta(map.delta_head(),1,next,indices,xyz))=="ok" && indices.empty(),"caught-up delta");
    map.reset(); require(map.delta_head()==0,"session reset kept old delta cursor");
}

void chunk_lifecycle() {
    Memory m(config(8));
    std::vector<float> xyz{9.f};
    require(m.allocated_slots()==0 && m.read_chunk(0,xyz) && xyz.empty(),"empty pool returned data");
    require(m.begin_frame(sec,{}),"start");
    auto removed=add(m,{1,0,0});
    add(m,{0,1,0});
    const auto inserted_version=m.chunk_revisions()[0];
    require(inserted_version==m.stats().revision && m.chunk_removal_revisions()[0]==0,
            "insert did not invalidate geometry chunk");
    add(m,{0,1,0});
    require(m.chunk_revisions()[0]==inserted_version,"unchanged exact hit invalidated geometry");
    for (int i=1;i<=3;++i) {
        auto t=sec+i*100*ms;
        require(m.update_pose(t,{}) && m.observe(removed,t,Evidence::Passes),"clear candidate");
    }
    require(m.allocated_slots()==2 && m.stats().points==1,"erased point shrank slot span");
    require(m.chunk_revisions()[0]>inserted_version &&
            m.chunk_removal_revisions()[0]==m.chunk_revisions()[0],"deletion omitted chunk invalidation");
    require(m.read_chunk(0,xyz) && xyz==std::vector<float>{0,1,0},"hole exposed retired geometry");
    require(m.begin_frame(2*sec,{}),"reuse frame");
    add(m,{0,0,1});
    const auto before=m.stats();
    require(m.read_chunk(0,xyz) && xyz==std::vector<float>{0,0,1,0,1,0},"slot reuse returned stale coordinate");
    require(m.read_chunk(127,xyz) && xyz.empty(),"valid tail chunk rejected");
    require(!m.read_chunk(128,xyz) && !m.read_chunk(UINT32_MAX,xyz) && xyz.empty(),"invalid chunk accepted");
    require(m.stats().revision==before.revision,"chunk query mutated map");
    m.reset();
    require(m.allocated_slots()==0 && m.read_chunk(0,xyz) && xyz.empty() &&
            m.stats().session!=before.session,"old geometry survived session reset");
    require(m.chunk_revisions()[0]==0 && m.chunk_removal_revisions()[0]==0,"reset retained chunk versions");
}

void spatial_clearance_queries() {
    Memory m(config(200));
    require(m.begin_frame(sec,{}),"spatial query seed");
    std::vector<PointId> ids;
    for(unsigned k=0;k<20;++k) ids.push_back(add(m,{.001+k*.0004,.001,.501}));
    const auto outside=add(m,{.025,.001,.501});
    add(m,{-1.,-.5,.5});
    const auto p=m.cube_points({.01,.01,.51},.02);
    require(p.size()==20 && m.cube_points({.01,.01,.51},.041).empty(),"bounded cube lookup wrong");
    for(const auto& v:p) require(v.position.x<.02 && v.position.x>=0 && v.position.z>=.5,
                                "cube returned nonmatching XYZ");
    std::uint32_t cursor=0;
    const auto all=m.block_centres(cursor,200000);
    require(all.size()==m.stats().blocks && cursor==0,"spatial directory omitted occupied block");
    require(m.begin_frame(2*sec,{}),"spatial clearance frame");
    require(!m.observe_confirmed_free(ids[0],sec+100*ms,sec+200*ms,3) &&
            !m.observe_confirmed_free(ids[0],sec+100*ms,sec+400*ms,2) &&
            !m.observe_confirmed_free(ids[0],sec,sec+400*ms,3) &&
            !m.observe_confirmed_free(ids[0],sec+800*ms,2*sec+100*ms,3),
            "unqualified free-cell certificate accepted");
    require(m.observe(ids[0],sec+300*ms,Evidence::Occluded),"shadow evidence");
    require(!m.observe_confirmed_free(ids[0],sec+100*ms,sec+500*ms,3),"clearance crossed intervening occlusion");
    for(unsigned k=1;k<20;++k)
        require(m.observe_confirmed_free(ids[k],sec+100*ms,sec+400*ms,3),"certified stale cell not cleared");
    require(alive(m,ids[0]) && alive(m,outside) && m.cube_points({.01,.01,.51},.02).size()==1 &&
            m.stats().cleared==19,"cell clearance lost protected or exterior geometry");
    require(!m.observe_confirmed_free(ids[1],sec+500*ms,sec+800*ms,3),"retired ID cleared twice");
    // Two negative cm buckets share the same 2 cm cell in block -1, bit 124.
    auto left=add(m,{-.018,-.018,.581}), right=add(m,{-.009,-.009,.599});
    auto occupied=[&]{return m.occupied_mask(-1,-1,5).value()[1] & (std::uint64_t{1}<<60);};
    require(occupied(),"negative subcell index");
    require(m.begin_frame(3*sec,{}) && m.observe_confirmed_free(left,2*sec+ms,2*sec+300*ms,3)
            && occupied(),"clearing one cm bucket removed a neighbouring occupant");
    require(m.observe_confirmed_free(right,2*sec+ms,2*sec+300*ms,3) && !occupied(),
            "empty subcell retained in directory");
    Memory empty(config(1));require(empty.begin_frame(sec,{}),"single slot seed");
    const auto last=add(empty,{1,0,.5});
    require(empty.begin_frame(2*sec,{}) &&
            empty.observe_confirmed_free(last,sec+100*ms,sec+400*ms,3),"last-point clearance");
    std::vector<float> xyz;
    require(empty.read_chunk(0,xyz) && xyz.empty() && empty.chunk_revisions()[0]>0 &&
            empty.chunk_removal_revisions()[0]==empty.chunk_revisions()[0],
            "empty chunk lost deletion version");
}

void dense_admission_budget() {
    Memory m(config(40000));require(m.begin_frame(sec,{}),"fairness seed");
    for(unsigned cell=0;cell<2000;++cell) for(unsigned j=0;j<20;++j)
        add(m,{3.001+.01*(cell%40)+.0002*j,.001+.01*(cell/40),.5});
    for(unsigned frame=1;frame<=4;++frame) {
        require(m.begin_frame(sec+frame*100*ms,{}),"dense coverage frame");
        for(unsigned cell=0;cell<800;++cell) for(unsigned j=0;j<20;++j)
            m.insert({-.799+.01*(cell%40)+.0002*j,-.499+.01*(cell/40),.5});
        if(frame==1) require(m.stats().far_replaced==8192,"growth budget is not bounded independently");
    }
    for(unsigned cell=0;cell<800;++cell)
        require(m.cell_points({-.798+.01*(cell%40),-.498+.01*(cell/40),.5}).size()==20,
                "late scan direction starved during near densification");
    require(m.stats().far_replaced==16000 && m.stats().points==40000,
            "densification replaced more than directly measured near detail");
}

void occupied_room_then_new_board() {
    // A sparse near wall must grow to the same per-cm limit as a wall encountered
    // before saturation. There is no geometric microcell or 96-offer growth gate.
    auto cfg=config(8000);
    Memory map(cfg);
    require(map.begin_frame(sec,{}),"far room seed");
    std::vector<PointId> far;
    for(unsigned k=0;k<400;++k) for(unsigned j=0;j<20;++j)
        far.push_back(add(map,{3.001+.01*(k%20)+.0002*j,.001+.01*(k/20),.5}));
    require(map.begin_frame(sec+100*ms,{}),"new near wall");
    std::vector<PointId> near_ids;
    for(unsigned k=0;k<200;++k) for(unsigned j=0;j<20;++j)
        near_ids.push_back(add(map,{.601+.01*(k%20)+.0002*j,-.499+.01*(k/20),.5}));
    require(map.stats().points==8000 && map.stats().far_replaced==4000 &&
            map.stats().cleared==0,"near wall did not take older far capacity");
    for(unsigned k=0;k<200;++k) {
        const auto cell=map.cell_points({.602+.01*(k%20),-.498+.01*(k/20),.5});
        require(cell.size()==20,"partly filled near cells froze after first coverage");
        for(const auto& p:cell) require(p.first_ns==sec+100*ms && p.support_frames==1,
                                      "incoming return inherited retired evidence");
    }
    require(map.begin_frame(sec+200*ms,{}),"fresh direct near observations");
    for(const auto& id:near_ids) {
        const auto p=map.locate(id);require(p.has_value(),"near geometry evicted for nearer peer");
        require(same(add(map,p->position),id),"exact measured coordinate changed identity");
    }
    // Far incoming observations have no license to evict this freshly observed
    // near surface, even if every far candidate fails the current-scan guard.
    for(unsigned k=0;k<2000;++k) map.insert({3.8,.0004*k,.7});
    for(const auto& id:near_ids) require(alive(map,id),"far new geometry displaced a current near return");
    require(map.stats().points<=cfg.capacity,"point pool exceeded capacity");
}
void same_range_densification() {
    Memory m(config(40000));
    require(m.begin_frame(sec,{}),"same-range seed");
    // These opposing arcs share a 1.2 m radius. No point can qualify for the
    // 10 cm far-distance advantage, and the entire replay is under the 5 s novelty age.
    auto arc=[](double angle,int row,int sample) -> Vec3 {
        return {1.2*std::cos(angle),1.2*std::sin(angle),.101+.02*row+.0002*sample};
    };
    for(int i=0;i<2000;++i) for(int j=0;j<20;++j)
        add(m,arc(-.6+.012*(i%100),i/100,j));
    for(int frame=0;frame<20;++frame) {
        require(m.begin_frame(3*sec+frame*100*ms,{}),"same-range sweep");
        for(int i=0;i<800;++i) for(int j=0;j<20;++j)
            m.insert(arc(2.76+.012*(i%40),i/40,j));
    }
    unsigned covered=0,samples=0;
    for(int i=0;i<800;++i) {
        const auto count=m.cell_points(arc(2.76+.012*(i%40),i/40,0)).size();
        covered+=(count>0);samples+=count;
    }
    require(m.stats().points==40000 && covered>=700 && samples>=8000 && !m.stats().cleared,
            "equal-range wall did not gain measured coverage at capacity");
    for(int i=0;i<2000;++i)
        require(!m.cell_points(arc(-.6+.012*(i%100),i/100,0)).empty(),"same-range donor lost last witness");
}

void gravity_window_and_stationary_admission() {
    Memory map(config(5));
    const Vec3 sole{7.,-3.,1.0};
    require(map.begin_frame(sec,sole),"gravity window start");
    const auto edge=add(map,{11.,-3.,2.79});
    const auto low=add(map,{7.,-3.,1.01});
    require(!map.insert({7.,-3.,.99}) && !map.insert({7.,-3.,2.81}) &&
            !map.insert({11.001,-3.,1.1}),"accepted a return outside the world-aligned cylinder");
    require(map.update_pose(sec+100*ms,{7.,-3.,1.1}) && !alive(map,low) && alive(map,edge) &&
            map.history(low).at(0).reason==EndReason::OutsideHeight,"height reclip missed or cleared radius edge");
    auto cfg=config(4);cfg.bucket_limit=2;
    Memory full(cfg);
    require(full.begin_frame(sec,{}),"stationary saturated seed");
    auto far=add(full,{3.9,0,.5});
    add(full,{3.4,0,.5});
    auto near=add(full,{.12,0,.5});
    add(full,{.25,0,.5});
    require(full.begin_frame(3*sec,{}),"stationary new geometry");
    add(full,{1.,0,.5});
    require(!alive(full,far) && alive(full,near) && full.stats().far_replaced==1,
            "new feature must displace distant unique geometry at a full stationary pool");
    Memory cell(cfg);
    require(cell.begin_frame(sec,{}),"cell seed");
    auto a=add(cell,{.001,0,.5});auto b=add(cell,{.009,0,.5});
    require(cell.begin_frame(4*sec,{}),"cell refreshed");
    add(cell,{.003,0,.5});
    require(!alive(cell,a) && alive(cell,b) && cell.stats().stale_cell_replaced==1 &&
            cell.stats().points==2,"a saturated centimetre cell froze at its first contents");
}

void separate_pressure_budgets() {
    auto cfg=config(1024);cfg.bucket_limit=1;
    Memory map(cfg);
    auto old=[](unsigned k){return Vec3{1.801+.02*(k%32),.001+.02*(k/32),.5};};
    require(map.begin_frame(sec,{}),"pressure seed frame");
    std::vector<PointId> ids;
    for(unsigned k=0;k<1024;++k) ids.push_back(add(map,old(k)));
    require(map.begin_frame(10*sec,{}),"pressure change frame");
    for(unsigned k=0;k<1024;++k) {
        auto measured=old(k);measured.x+=.004;map.insert(measured);
    }
    const auto local=map.stats().capacity_replaced;
    require(local==256,"occupied-cell replacement budget was not reached exactly");
    require(alive(map,ids.back()) && same(ids.back(),add(map,old(1023))) &&
            map.locate(ids.back())->last_direct_ns==10*sec && map.locate(ids.back())->evidence_ns==10*sec &&
            map.locate(ids.back())->support_frames==2,
            "detail pressure suppressed exact direct corroboration");
    unsigned new_cells=0;
    for(unsigned k=0;k<1024;++k) {
        new_cells+=map.insert({-1.+.02*(k%32),-.8+.02*(k/32),.5}).has_value();
    }
    require(new_cells>=700 && new_cells<=1024 && map.stats().capacity_replaced==local+new_cells &&
            map.stats().points==1024,"old-cell work exhausted new-area admission or bypassed its limit");
}

void full_pool() {
    Memory m;
    require(m.begin_frame(sec,{}),"stress frame");
    const auto start=std::chrono::steady_clock::now();
    for (int z=0;z<14;++z)
        for (int y=0;y<128;++y)
            for (int x=0;x<256;++x)
                for (int n=0;n<16;++n)
                    add(m,{x*0.01+0.001+n*0.0004,y*0.01+0.002,z*0.01+0.003});
    for (int z=16;z<48;++z)
        for (int y=0;y<128;++y)
            for (int x=0;x<256;++x)
                add(m,{x*0.01+0.001,y*0.01+0.002,z*0.01+0.003});
    const auto st=m.stats();
    require(st.points==8388608 && st.buckets==1507328 && !st.index_rejected,"production pool not full");
    require(m.allocated_slots()==st.points,"full slot span mismatch");
    const auto preview=m.overview(Memory::overview_limit+1);
    require(preview.size()>8192 && preview.size()<=Memory::overview_limit,"expanded preview limit");
    std::vector<float> xyz;
    std::uint32_t index=0;
    constexpr std::uint32_t dense=14*128*256*16;
    for (std::uint32_t chunk=0;chunk<Memory::chunk_count;++chunk) {
        require(m.read_chunk(chunk,xyz) && xyz.size()==3*Memory::chunk_slots,"short full-pool chunk");
        for (std::size_t j=0;j<xyz.size();j+=3,++index) {
            // Derive the exact expected coordinate from the fixture's insertion order,
            // independent of slot metadata, iterators and the export implementation.
            const auto cell=index<dense ? index/16 : index-dense;
            const auto n=index<dense ? index%16 : 0U;
            const auto z=cell/(128*256)+(index<dense ? 0U : 16U);
            require(xyz[j]==float((cell%256)*.01+.001+n*.0004) &&
                    xyz[j+1]==float((cell/256%128)*.01+.002) &&
                    xyz[j+2]==float(z*.01+.003),"chunk missing, duplicated or misplaced a true coordinate");
        }
    }
    require(index==st.points && m.stats().revision==st.revision,"full export mutated or omitted a slot");
    require(!m.insert({-0.5,0,0}) && m.stats().pool_rejected==1,"full independent pool overrun");
    require(m.region({1,0.5,0.03},{3,2,1},1000000).points.size()==4096,"unbounded query");
    require(m.update_pose(sec+ms,{0.001,0,0}),"full pool trajectory");
    std::cout << "production_pool points=" << st.points << " buckets=" << st.buckets
              << " blocks=" << st.blocks << " fixed_bytes=" << st.fixed_bytes << " elapsed_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-start).count()
              << '\n';
}

template<class T>
void read_values(std::ifstream& in,T* dst,std::size_t count) {
    if (!in.read(reinterpret_cast<char*>(dst),static_cast<std::streamsize>(sizeof(T)*count)))
        throw std::runtime_error("truncated replay input");
}

// replay_reserve.py provides validated little-endian host data and preserves source order.
void replay(const char* path,unsigned capacity,double reserve) {
    std::ifstream input(path,std::ios::binary);
    auto cfg=config(capacity);
    cfg.coverage_reserve_fraction=reserve;
    Memory m(cfg);
    std::uint32_t frames{};
    read_values(input,&frames,1);
    require(frames>0 && frames<=10000,"unexpected frame count");
    std::uint32_t first_full{},first_reserve_rejection{};
    std::uint64_t input_points{};
    for (std::uint32_t frame=1;frame<=frames;++frame) {
        std::int64_t stamp{};
        double base[3];
        std::uint32_t count{};
        read_values(input,&stamp,1);
        read_values(input,base,3);
        read_values(input,&count,1);
        require(count<=200000,"oversize input cloud");
        std::vector<float> xyz(3ULL*count);
        read_values(input,xyz.data(),xyz.size());
        require(m.begin_frame(stamp,{base[0],base[1],base[2]}),"invalid replay frame pose");
        for (std::size_t i=0;i<xyz.size();i+=3)
            m.insert({xyz[i],xyz[i+1],xyz[i+2]});
        input_points+=count;
        const auto state=m.stats();
        if (!first_full && state.points==capacity) first_full=frame;
        if (!first_reserve_rejection && state.coverage_reserve_rejected) first_reserve_rejection=frame;
    }
    require(input.peek()==std::ifstream::traits_type::eof(),"trailing replay input");
    const auto s=m.stats();
    require(input_points==s.points+s.height_clipped+s.forgotten+s.capacity_replaced+s.merged+s.bucket_rejected+s.pool_rejected+
            s.index_rejected+s.range_rejected+s.coverage_reserve_rejected+s.invalid_rejected,
            "replay admission accounting mismatch");
    std::cout << "{\"capacity\":" << capacity << ",\"frames\":" << frames << ",\"input_points\":" << input_points
              << ",\"reserve_fraction\":" << reserve << ",\"reserve_slots\":" << s.coverage_reserve_slots
              << ",\"retained_points\":" << s.points << ",\"covered_cm_buckets\":" << s.buckets
              << ",\"first_reserve_rejection_frame\":" << first_reserve_rejection
              << ",\"first_full_frame\":" << first_full << ",\"reserve_rejected\":" << s.coverage_reserve_rejected
              << ",\"pool_rejected\":" << s.pool_rejected << ",\"bucket_rejected\":" << s.bucket_rejected
              << ",\"index_rejected\":" << s.index_rejected << ",\"range_rejected\":" << s.range_rejected
              << ",\"invalid_rejected\":" << s.invalid_rejected << ",\"merged\":" << s.merged
              << ",\"range_forgotten\":" << s.forgotten << ",\"local_detail_replaced\":" << s.local_detail_replaced
              << ",\"new_bucket_replaced\":" << s.new_bucket_replaced
              << ",\"measurement_renewed\":" << s.measurement_renewed
              << ",\"replacement_budget_skipped\":" << s.replacement_budget_skipped << "}\n";
}
// The fixture rotates all three axes: a 3/5,4/5 yaw composed with a 5/13,12/13 pitch.
constexpr std::array<double,12> anchor_transform{
    3./13,-4./5,36./65,1.25, 4./13,3./5,48./65,-2.125, -12./13,0,5./13,.75};
Vec3 map_point(Vec3 a) {
    const double rotated_x=(5*a.x+12*a.z)/13;
    return {1.25+(3*rotated_x-4*a.y)/5, -2.125+(4*rotated_x+3*a.y)/5,
            .75+(-12*a.x+5*a.z)/13};
}
bool near(Vec3 p,Vec3 q,double e=3e-7) {
    return std::abs(p.x-q.x)<=e && std::abs(p.y-q.y)<=e && std::abs(p.z-q.z)<=e;
}

void rotated_anchor_contract() {
    auto cfg=config(160);
    Memory m(cfg);
    require(m.set_anchor_to_map(anchor_transform),"valid rigid registration rejected");
    for (int variant=0;variant<5;++variant) {
        auto invalid=anchor_transform;
        if(variant==0) for(auto i:{0,4,8}) invalid[i]=-invalid[i];
        if(variant==1) invalid[0]+=.02;
        if(variant==2) invalid[7]=std::numeric_limits<double>::infinity();
        if(variant==3) invalid[10]=std::numeric_limits<double>::quiet_NaN();
        if(variant==4) invalid[5]=std::numeric_limits<double>::max();
        require(!m.set_anchor_to_map(invalid),"nonrigid or nonfinite anchor accepted");
    }
    const Vec3 origin{1.25,-2.125,-.4};
    require(m.begin_frame(sec,origin) && !m.set_anchor_to_map(anchor_transform),
            "registration changed after first accepted pose");
    std::vector<Vec3> expected;
    for (int i=0;i<20;++i) {
        const auto p=map_point({.001+i*.00032,.002,.006});
        expected.push_back(p);
        add(m,p);
    }
    require(!m.insert(map_point({.0097,.002,.006})) && m.stats().buckets==1,
            "cm density must use one fixed historical grid");
    require(m.cube_points(map_point({.0045,.002,.006}),.02).size()==20,
            "rotated cube lookup lost actual positions");
    std::uint32_t block_cursor=0;
    const auto block_centers=m.block_centres(block_cursor,200000);
    require(block_centers.size()==1 && near(block_centers[0],map_point({.05,.05,.05})),
            "historical block center not transformed to map");
    require(!m.insert(Vec3{origin.x+4.01,origin.y,.75}) && m.stats().range_rejected==1,
            "rigid frame radius admission");
    require(!m.insert({std::numeric_limits<double>::infinity(),0,0}),"nonfinite map data accepted");
    expected.push_back(Vec3{origin.x+3.99,origin.y,.75}); add(m,expected.back());

    // A long, thin world-aligned box crosses several rotated historical blocks. Other
    // occupied points fit its inverse AABB but not its map-space y or z extent.
    const auto c=map_point({1.,.7,.6});
    const Vec3 half{.8,.012,.015};
    std::set<std::uint64_t> inside;
    for(auto d:{Vec3{-.78,0,0},Vec3{.77,.009,.009},Vec3{0,.12,0},Vec3{0,0,.14}}) {
        const Vec3 p{c.x+d.x,c.y+d.y,c.z+d.z};
        const auto id=add(m,p);expected.push_back(p);
        if(std::abs(d.y)<=half.y && std::abs(d.z)<=half.z) inside.insert(id.value);
    }
    const auto region=m.region(c,half,2);
    require(region.points.size()==2 && !region.truncated && m.region(c,half,1).truncated,
            "rotated broad phase or exact limit incorrect");
    for(const auto& p:region.points) require(inside.erase(p.id.value)==1,"map clipping returned an exterior point");
    require(inside.empty(),"rotated region lost a point");

    std::uint32_t cursor=0;
    const auto sampled=m.sample(cursor,256);
    auto all=m.overview(256);
    std::vector<float> chunk;
    require(m.read_chunk(0,chunk) && chunk.size()==3*expected.size() && all.size()==expected.size() &&
            sampled.size()==expected.size(),"rotated full map size mismatch");
    const auto preview=m.overview(3);
    for (const auto p:preview) {
        bool found=false;for(const auto q:expected) found|=near(p,q);
        require(found,"sparse overview is not in map");
    }
    for (std::size_t i=0;i<expected.size();++i) {
        const auto query=m.locate(sampled[i].id);
        require(query && near(query->position,expected[i]) && near(sampled[i].position,expected[i]) &&
                near({chunk[3*i],chunk[3*i+1],chunk[3*i+2]},expected[i]),"public read in wrong frame");
        bool found=false;for(const auto q:all) found|=near(q,expected[i]);
        require(found,"complete overview lost map point");
    }
    const auto singleton=m.region(sampled.back().position,{},1);
    require(singleton.points.size()==1 && same(singleton.points[0].id,sampled.back().id),
            "zero-volume map query at a transformed position");

    const auto t1=sec+100*ms,t2=sec+200*ms;
    const Vec3 v1{origin.x+.1,origin.y,origin.z},v2{origin.x+.2,origin.y,origin.z};
    require(m.update_pose(t1,v1) && m.update_pose(t2,v2) && m.begin_lagged_frame(t1,v1),
            "delayed registered pose in map");
    require(!m.insert({origin.x+4.15,origin.y,.75}) && !m.insert({origin.x-3.85,origin.y,.75}),
            "both source and present range limits must hold after registration");
    require(same(add(m,expected[0]),sampled[0].id) && m.locate(sampled[0].id)->last_direct_ns==t1 &&
            m.stats().pose_ns==t2,"delayed point changed frame or ID");

    m.reset();
    require(!m.locate(sampled[0].id) && m.begin_frame(sec,{}),"reset retained a historical session");
    for(int i=0;i<20;++i) add(m,{.002+i*.0002,.003,.002});
    require(!m.insert({.009,.003,.002}) && m.stats().buckets==1,"reset did not restore identity cm grid");
    m.reset();
    require(m.set_anchor_to_map(anchor_transform),"reset did not release frame registration");
}

void live_history_handoff() {
    std::string records;
    auto field=[&](auto v){records.append(reinterpret_cast<const char*>(&v),sizeof(v));};
    auto row=[&](std::uint64_t id,float x,std::int64_t first,std::int64_t direct,
                 std::int64_t evidence,std::uint16_t supports,std::uint8_t verdict) {
        field(id);field(std::uint32_t(0));field(x);field(0.f);field(0.f);
        field(first);field(direct);field(evidence);field(supports);field(verdict);
    };
    row(5ULL<<32,1.f,100,120,125,4,2);
    row((3ULL<<32)+1,2.f,123,123,123,1,1);
    // CRC generated independently with Python struct.pack and zlib.crc32.
    constexpr std::uint32_t crc=2423048795U;
    Stats old;old.session=17;old.revision=80;old.points=2;old.forgotten=3;
    Memory map(config(2));
    std::istringstream input(records);map.restore_full_history(input,old,130,crc);
    const PointId id{17,5ULL<<32};
    const auto p=map.locate(id);
    require(map.occupied_mask(10,0,0).value()[0]==1,"handoff omitted occupancy");
    require(p && p->position.x==1. && p->first_ns==100 && p->last_direct_ns==120 &&
            p->evidence_ns==125 && p->visibility==Evidence::Occluded && p->support_frames==4,
            "live historical identity and evidence must survive source handoff");
    require(map.stats().points==2 && map.stats().revision==80 && map.stats().forgotten==3,
            "source handoff must preserve pool and cumulative removals");
    require(map.begin_frame(150,{}) && map.insert({1.,0.,0.})->value==id.value &&
            map.locate(id)->last_direct_ns==150,"a new registered hit must reuse the inherited exact coordinate");
    Memory anchored(config(2));std::istringstream same_seed(records);
    require(anchored.set_anchor_to_map(anchor_transform),"anchor before restoration");
    require(!anchored.occupied_mask(0,0,0),"rotated directory advertised map axis occupancy");
    anchored.restore_full_history(same_seed,old,130,crc);
    require(!anchored.set_anchor_to_map(anchor_transform),"populated seed accepted registration change");
    const auto historical=anchored.locate(id);
    require(historical && near(historical->position,map_point({1,0,0})) && historical->first_ns==100 &&
            historical->last_direct_ns==120 && historical->evidence_ns==125 &&
            historical->support_frames==4 && historical->visibility==Evidence::Occluded &&
            anchored.stats().session==17 && anchored.stats().revision==80,"rotated handoff history changed");
    require(anchored.begin_frame(150,{1.25,-2.125,-.4}) && same(add(anchored,historical->position),id) &&
            anchored.locate(id)->last_direct_ns==150,"round-trip through the current map did not preserve the old ID");
    for (const auto& bad: {records.substr(1),records+"x",records}) {
        Memory empty(config(2));std::istringstream stream(bad);
        bool failed=false;
        try {empty.restore_full_history(stream,old,130,crc+1);}
        catch(const std::runtime_error&) {failed=true;}
        require(failed,"invalid handoff must not start serving");
    }
}
}  // namespace

int main(int argc,char** argv) {
    try {
        if (argc==5 && std::string(argv[1])=="--replay-bin") {
            replay(argv[2],std::stoul(argv[3]),std::stod(argv[4]));
            return 0;
        }
        coordinates_and_frames();
        delayed_native_batch();
        capacity_and_history();
        unlabelled_coverage_reserve();
        geometry_replacement();
        chunk_lifecycle();
        slot_delta_cursor();
        spatial_clearance_queries();
        dense_admission_budget();
        same_range_densification();
        occupied_room_then_new_board();
        live_history_handoff();
        rotated_anchor_contract();
        visibility();
        range_retention();
        gravity_window_and_stationary_admission();
        separate_pressure_budgets();
        if (argc==2 && std::string(argv[1])=="--stress") full_pool();
        std::cout << "all memory cases passed\n";
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << '\n';
        return 1;
    }
}
