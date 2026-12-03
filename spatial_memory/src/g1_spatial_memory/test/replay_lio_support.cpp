// Standalone A/B reader for replay_lio_support.py's little-endian, receipt-ordered event stream.
#include "g1_spatial_memory/lio_surface_support.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

using namespace g1_spatial_memory;
namespace {
using Triple=std::array<float,3>;
using Stamp=std::int64_t;

template<class T> void read(std::istream& in,T* data,std::size_t n=1) {
    if (!in.read(reinterpret_cast<char*>(data),sizeof(T)*n)) throw std::runtime_error("truncated input");
}
template<class T> void write(std::ostream& out,const T* data,std::size_t n=1) {
    if (!out.write(reinterpret_cast<const char*>(data),sizeof(T)*n)) throw std::runtime_error("output failed");
}
Vec3 xyz(const Triple& v) { return {v[0],v[1],v[2]}; }
std::vector<Triple> cloud(std::istream& in) {
    std::uint32_t n;
    read(in,&n);
    if (n>131072) throw std::runtime_error("oversize source cloud");
    std::vector<Triple> points(n); read(in,points.data(),n); return points;
}
void native(LioSurfaceSupport& support,Stamp t,const std::vector<Triple>& points) {
    if (!support.begin_native(t)) return;
    const auto take=std::min<std::size_t>(points.size(),8192);
    for(std::size_t j=0;j<take;++j) support.native_point(xyz(points[j*points.size()/take]));
}

void replay(const std::string& mode,const char* input,const char* selected_file,const char* pool_file) {
    std::ifstream in(input,std::ios::binary);
    std::ofstream selected(selected_file,std::ios::binary),pool(pool_file,std::ios::binary);
    if(!in || !selected || !pool) throw std::runtime_error("cannot open replay files");
    char magic[4]; read(in,magic,4);
    if(std::string(magic,4)!="LSP1") throw std::runtime_error("wrong replay format");
    std::uint32_t frames,events; read(in,&frames);read(in,&events);
    if(!frames || events<frames || events>100000) throw std::runtime_error("bad event count");
    LioSurfaceSupport support(6.);
    Memory map;
    std::map<Stamp,std::vector<Triple>> pending;
    std::map<Stamp,std::uint32_t> source_frame;
    Stamp latest=0;
    const bool enabled=mode=="on",direct=mode=="native";
    bool native_seen=false;
    std::map<Stamp,Vec3> confirmed;
    std::vector<bool> selected_written(frames,false);
    std::uint64_t native_batches=0,late_native=0,native_rejected=0;
    std::uint64_t raw=0,admitted=0;
    auto integrate_native=[&](Stamp t,const std::vector<Triple>& pts) {
        const auto ref=confirmed.find(t);
        if(ref==confirmed.end()) {++native_rejected;return;}
        const bool delayed=t<latest;
        const bool open=delayed ? map.begin_lagged_frame(t,ref->second) : map.begin_frame(t,ref->second);
        if(!open) {++native_rejected;return;}
        ++native_batches;if(delayed) ++late_native;
        const auto index=source_frame.at(t);
        std::vector<Triple> accepted;
        const auto n=std::min<std::size_t>(pts.size(),16000);
        for(size_t i=0;i<n;++i){
            const auto& v=pts[i*pts.size()/n];accepted.push_back(v);map.insert(xyz(v));
        }
        admitted+=n;
        const auto count=static_cast<std::uint32_t>(n);
        write(selected,&index);write(selected,&count);write(selected,accepted.data(),n);
        selected_written[index]=true;
    };
    const auto start=std::chrono::steady_clock::now();
    for(std::uint32_t ev=0;ev<events;++ev) {
        char kind; Stamp t; read(in,&kind);read(in,&t);
        if(kind=='A') {
            auto pts=cloud(in);
            if(direct) {
                if(t<=latest) integrate_native(t,pts);
                else {pending[t]=std::move(pts);if(pending.size()>8){++native_rejected;pending.erase(pending.begin());}}
                continue;
            }
            if(!enabled) continue;
            native_seen=true;
            if(t<=latest) native(support,t,pts);
            else { pending[t]=std::move(pts); if(pending.size()>3) pending.erase(pending.begin()); }
            continue;
        }
        if(kind!='R') throw std::runtime_error("unknown event");
        std::uint32_t index; std::array<double,7> pose;
        read(in,&index);read(in,pose.data(),pose.size());
        const auto pts=cloud(in);
        if(index>=frames || t<=latest) throw std::runtime_error("out-of-order recorded LIO integration");
        latest=t; source_frame.emplace(t,index);
        const Vec3 base{pose[0],pose[1],pose[2]};
        if(direct) {
            if(!map.update_pose(t,base)) throw std::runtime_error("bad native source pose");
            confirmed.emplace(t,base);
            if(confirmed.size()>8) confirmed.erase(confirmed.begin());
            auto it=pending.find(t);
            if(it!=pending.end()) {integrate_native(t,it->second);pending.erase(it);}
            continue;
        }
        if(!map.begin_frame(t,base)) throw std::runtime_error("invalid pose");
        if(native_seen) support.begin_frame(t,base,{pose[3],pose[4],pose[5],pose[6]});
        std::vector<Triple> accepted;
        for(const auto& v:pts) {
            ++raw;
            if(!native_seen || support.keep(xyz(v))) {
                accepted.push_back(v); map.insert(xyz(v)); ++admitted;
            }
        }
        const std::uint32_t count=static_cast<std::uint32_t>(accepted.size());
        write(selected,&index); write(selected,&count);write(selected,accepted.data(),count);
        while(!pending.empty() && pending.begin()->first<=t) {
            if(pending.begin()->first==t) native(support,t,pending.begin()->second);
            pending.erase(pending.begin());
        }
    }
    if(source_frame.size()!=frames || in.peek()!=std::ifstream::traits_type::eof())
        throw std::runtime_error("frame count or file extent mismatch");
    const auto process_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    if(direct) {
        native_rejected+=pending.size();
        const std::uint32_t zero=0;
        for(std::uint32_t i=0;i<frames;++i) if(!selected_written[i]) {write(selected,&i);write(selected,&zero);}
    }
    const auto stats=map.stats();
    const auto filters=support.stats();
    std::vector<std::vector<Triple>> retained(frames);
    std::uint32_t cursor=0;
    for(std::uint32_t start=0;start<map.allocated_slots();start+=65536) {
        const auto n=std::min(65536U,map.allocated_slots()-start);
        for(const auto& v:map.sample(cursor,n)) {
            retained[source_frame.at(v.first_ns)].push_back({float(v.position.x),float(v.position.y),float(v.position.z)});
        }
    }
    for(std::uint32_t i=0;i<frames;++i) {
        const auto n=static_cast<std::uint32_t>(retained[i].size());
        write(pool,&i);write(pool,&n);write(pool,retained[i].data(),n);
    }
    std::cout<<"{\"registered_considered\":"<<raw<<",\"selected\":"<<admitted<<",\"stored_points\":"<<stats.points
             <<",\"integration_and_stream_io_ms\":"<<process_ms
             <<",\"native_batches_inserted\":"<<native_batches<<",\"native_batches_lagged\":"<<late_native
             <<",\"native_batches_rejected\":"<<native_rejected
             <<",\"covered_buckets\":"<<stats.buckets<<",\"replaced\":"<<stats.capacity_replaced
             <<",\"native_frames\":"<<filters.native_frames<<",\"stable_tests\":"<<filters.stable_tests
             <<",\"withheld\":"<<filters.suppressed<<",\"protected_feature_kept\":"<<filters.sparse_feature_kept
             <<",\"unfiltered_frames\":"<<filters.complete_frames<<",\"support_resets\":"<<filters.resets
             <<",\"fit_budget_skipped\":"<<filters.fit_budget_skipped<<",\"tile_limit_hits\":"<<filters.unsupported_tiles
             <<",\"support_tiles\":"<<filters.tiles<<",\"support_stable_tiles\":"<<filters.stable_tiles<<"}\n";
}
}
int main(int argc,char** argv) {
    try {
        if(argc!=5 || (std::string(argv[1])!="on" && std::string(argv[1])!="off" && std::string(argv[1])!="native"))
            throw std::runtime_error("usage: replay_lio_support on|off|native events.bin selected.bin pool.bin");
        replay(argv[1],argv[2],argv[3],argv[4]);
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
