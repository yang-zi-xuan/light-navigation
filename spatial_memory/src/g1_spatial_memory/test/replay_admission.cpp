// Build this same reader against each package version to compare the actual Memory core.
#include "g1_spatial_memory/memory.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
using namespace g1_spatial_memory;

template<class T>
void read(std::istream& in,T* dest,std::size_t count) {
    if (!in.read(reinterpret_cast<char*>(dest),sizeof(T)*count)) throw std::runtime_error("truncated replay");
}

int main(int argc,char** argv) {
    if (argc!=5) return 2;
    Config cfg;
    cfg.capacity=std::stoul(argv[2]); cfg.bucket_limit=std::stoul(argv[3]);
    Memory memory(cfg);
    std::ifstream in(argv[1],std::ios::binary);
    std::uint32_t frames{},first_full=0;
    read(in,&frames,1);
    if (frames!=149) throw std::runtime_error("requires the 149-frame archive");
    std::vector<double> times;
    for (unsigned frame=1; frame<=frames; ++frame) {
        std::int64_t t; double base[3]; std::uint32_t count;
        read(in,&t,1); read(in,base,3); read(in,&count,1);
        if (count>200000) throw std::runtime_error("cloud too large");
        std::vector<float> xyz(3u*count);
        read(in,xyz.data(),xyz.size());
        auto start=std::chrono::steady_clock::now();
        if (!memory.begin_frame(t,{base[0],base[1],base[2]})) throw std::runtime_error("invalid pose");
        for (size_t j=0;j<xyz.size();j+=3) memory.insert({xyz[j],xyz[j+1],xyz[j+2]});
        times.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
        auto s=memory.stats();
        if (!first_full && s.points==cfg.capacity) first_full=frame;
        if (frame==119) {
            // In this short sequence nothing expires. Every replacement reuses its slot.
            if(s.forgotten || s.cleared) throw std::runtime_error("expected dense slot range at train cutoff");
            std::ofstream out(argv[4],std::ios::binary);
            std::uint32_t cursor=0;
            for (unsigned remaining=s.points;remaining>0;) {
                auto n=std::min(remaining,65536u);
                auto points=memory.sample(cursor,n);
                if(points.size()!=n) throw std::runtime_error("unexpected empty slot");
                for (const auto& point:points) {
                    const auto& v=point.position; const float row[]={float(v.x),float(v.y),float(v.z)};
                    out.write(reinterpret_cast<const char*>(row),sizeof(row));
                }
                remaining-=n;
            }
            if(!out) throw std::runtime_error("could not save train map");
        }
    }
    auto s=memory.stats();
    std::sort(times.begin(),times.end());
    std::cout << "{\"points\":" << s.points << ",\"buckets\":" << s.buckets
              << ",\"first_full_frame\":" << first_full << ",\"capacity_replaced\":" << s.capacity_replaced
              << ",\"pool_rejected\":" << s.pool_rejected << ",\"bucket_rejected\":" << s.bucket_rejected
              << ",\"reserve_rejected\":" << s.coverage_reserve_rejected
              << ",\"frame_p95_ms\":" << times[static_cast<size_t>(std::ceil(.95*frames))-1] << "}\n";
}
