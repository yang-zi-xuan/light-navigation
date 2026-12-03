#include "g1_spatial_memory/lio_surface_support.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace g1_spatial_memory;
namespace {
constexpr std::int64_t dt=100000000;
constexpr std::array<double,4> forward{0,0,0,1};
void check(bool ok,const char* detail) { if (!ok) throw std::runtime_error(detail); }

// One stable observation plane with symmetric 2 mm scatter and at least 20 mm in both tangent axes.
void train(LioSurfaceSupport& s,int first,int end,bool native) {
    for (int frame=first;frame<=end;++frame) {
        s.begin_frame(frame*dt,{},forward);
        for (int i=0;i<7;++i) for (int j=0;j<7;++j)
            s.keep({.012+.021*i,.012+.021*j,.080+(((i+j+frame)%2) ? .002 : -.002)});
        if(native) {
            check(s.begin_native(frame*dt),"confirmed native rejected");
            s.native_point({.077,.077,.080});
        }
    }
}

void cases() {
    LioSurfaceSupport s(6.);
    check(!s.begin_native(dt),"accepted native before any valid pose/cloud");
    train(s,1,6,false);
    s.begin_frame(7*dt,{},forward);
    for(int i=0;i<8;++i) check(s.keep({.081,.082,.085}),"suppression without native support");
    check(!s.begin_native(8*dt),"future centroid used as evidence");
    check(s.begin_native(7*dt),"missing same-stamp native");
    s.native_point({.080,.080,.080});
    for(int i=0;i<8;++i) check(s.keep({.081,.082,.085}),"same-stamp centroid affected the current frame");
    train(s,8,8,true);
    s.begin_frame(9*dt,{},forward);
    check(s.keep({.083,.083,.085}),"lost first thin feature");
    check(!s.keep({.083,.083,.0851}),"supported moderate noise always preserved");
    check(s.keep({.083,.083,.108}),"lost second surface outside noise band");
    check(s.keep({.152,.152,.085}),"lost unsupported tile edge");
    check(s.keep({.083,.083,.0802}),"removed near-plane measured point");
    for(int frame=10;frame<=12;++frame) {
        s.begin_frame(frame*dt,{},forward);
        const bool retained=s.keep({.083,.083,.085});
        if(frame==11) check(retained,"persistent offset did not regain support");
        check(s.begin_native(frame*dt),"genuine source");
        s.native_point({.08,.08,.08});
    }
    train(s,13,15,true);
    s.begin_frame(16*dt,{},forward);
    for(int i=0;i<10;++i) check(s.keep({.083,.083,.085}),"periodic raw frame lost detail");
    s.begin_frame(17*dt,{.5,0,0},forward);
    for(int i=0;i<10;++i) check(s.keep({.083,.083,.085}),"viewpoint jump retained gate");
    check(!s.begin_native(16*dt),"inherited native stamp past view reset");
    s.reset();
    train(s,20,25,true);
    s.begin_frame(26*dt,{},forward);
    check(s.begin_native(26*dt),"valid native");
    s.native_point({.08,.08,.12}); // Native centroid contradicts the historical plane.
    s.begin_frame(27*dt,{},forward);
    for(int i=0;i<10;++i) check(s.keep({.083,.083,.085}),"ambiguous native supports suppression");
    s.begin_frame(40*dt,{},forward);
    check(!s.begin_native(27*dt),"old native accepted beyond gap");
    check(s.stats().suppressed>0 && s.stats().resets>=3,"diagnostic mismatch");
}
}
int main() {
    try { cases(); std::cout<<"all LIO support cases passed\n"; }
    catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
