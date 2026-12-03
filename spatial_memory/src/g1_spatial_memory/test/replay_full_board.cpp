// Replay recorded returns onto a geometrically reconstructed full pool.
// The F32 snapshot contains XYZ only. Existing points are seeded as single,
// unlabelled observations; their original visibility, IDs and timestamps are unavailable.
#include "g1_spatial_memory/memory.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace g1_spatial_memory;
namespace {
using Triple=std::array<float,3>;
template<class T> void read(std::istream& f,T* out,size_t n=1) {
    if(!f.read(reinterpret_cast<char*>(out),n*sizeof(T))) throw std::runtime_error("truncated replay");
}
Vec3 xyz(const Triple& p){return {p[0],p[1],p[2]};}
std::vector<unsigned> roi_counts(const Memory& m,const std::vector<Vec3>& rois,Vec3 center,Vec3 normal) {
    std::vector<unsigned> counts;
    for(auto q:rois) {
        const auto region=m.region(q,{.035,.035,.035},4096);
        if(region.truncated) throw std::runtime_error("truncated ROI");
        unsigned count=0;
        for(const auto& v:region.points){
            const auto p=v.position;
            if(std::abs((p.x-center.x)*normal.x+(p.y-center.y)*normal.y+(p.z-center.z)*normal.z)<=.025)++count;
        }
        counts.push_back(count);
    }
    return counts;
}
}
int main(int argc,char** argv) {
    try {
        if(argc!=4)throw std::runtime_error("usage: replay_full_board on|off full.f32 events.bin");
        Config cfg;
        cfg.coverage_neighbour_donors=std::string(argv[1])=="on";
        // A recorded final pool already contains the results of the reserve policy.
        // Disable the reserve while reconstructing its existing cells. Once full,
        // both settings impose the same reserve/capacity restrictions.
        cfg.coverage_reserve_fraction=0.;
        Memory map(cfg);
        std::ifstream scene(argv[2],std::ios::binary),events(argv[3],std::ios::binary);
        std::uint32_t frames,nroi;std::int64_t start;Vec3 base,center,normal;
        read(events,&frames);read(events,&start);read(events,&base);read(events,&center);read(events,&normal);read(events,&nroi);
        if(!frames||frames>2000||!nroi||nroi>128) throw std::runtime_error("invalid input header");
        std::vector<Vec3> rois(nroi);read(events,rois.data(),nroi);
        std::int64_t seed_stamp=start-100000000;
        map.begin_frame(seed_stamp,base);
        std::vector<Vec3> outside;
        for(std::uint32_t i=0;i<cfg.capacity;++i){
            Triple v;read(scene,&v);
            if(!map.insert(xyz(v))) outside.push_back(xyz(v));
        }
        if(scene.peek()!=std::ifstream::traits_type::eof()||outside.size()>1024) throw std::runtime_error("invalid full scene");
        for(auto p:outside){map.begin_frame(++seed_stamp,p);if(!map.insert(p))throw std::runtime_error("seed point rejected");}
        map.update_pose(++seed_stamp,base);
        const auto initial=map.stats();
        if(initial.points!=cfg.capacity)throw std::runtime_error("seed did not reconstruct a full pool");
        const auto before=roi_counts(map,rois,center,normal);
        std::vector<double> ms;
        std::vector<unsigned> first(nroi,0);
        for(std::uint32_t i=0;i<frames;++i) {
            std::int64_t t;Vec3 origin;std::uint32_t n;
            read(events,&t);read(events,&origin);read(events,&n);
            if(n>131072)throw std::runtime_error("oversize cloud");
            std::vector<Triple> pts(n);read(events,pts.data(),n);
            const auto start_time=std::chrono::steady_clock::now();
            if(!map.begin_frame(t,origin))throw std::runtime_error("bad source time");
            for(const auto& v:pts)map.insert(xyz(v));
            ms.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start_time).count());
            const auto counts=roi_counts(map,rois,center,normal);
            for(unsigned j=0;j<nroi;++j) if(counts[j]&&!first[j])first[j]=i+1;
        }
        const auto after=roi_counts(map,rois,center,normal);
        std::sort(ms.begin(),ms.end());
        const auto result=map.stats();
        auto numbers=[](const std::vector<unsigned>& vals){std::cout<<"[";for(unsigned i=0;i<vals.size();++i)std::cout<<(i?",":"")<<vals[i];std::cout<<"]";};
        std::cout<<"{\"seed_points\":"<<initial.points<<",\"seed_buckets\":"<<initial.buckets
                 <<",\"seed_with_outside_source_pose\":"<<outside.size()<<",\"frames\":"<<frames<<",\"roi_before\":";numbers(before);
        std::cout<<",\"roi_after\":";numbers(after);std::cout<<",\"first_roi_frame\":";numbers(first);
        std::cout<<",\"points\":"<<result.points<<",\"buckets\":"<<result.buckets<<",\"new_bucket_replaced\":"<<result.new_bucket_replaced
                 <<",\"neighbourhood_probes\":"<<result.neighbourhood_probes<<",\"neighbourhood_replaced\":"<<result.neighbourhood_replaced
                 <<",\"weak_detail_requests\":"<<result.weak_detail_requests<<",\"weak_detail_replaced\":"<<result.weak_detail_replaced
                 <<",\"pool_rejected\":"<<result.pool_rejected<<",\"forgotten\":"<<result.forgotten
                 <<",\"frame_median_ms\":"<<ms[frames/2]<<",\"frame_p95_ms\":"<<ms[95*frames/100]<<"}\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
