#include "g1_spatial_memory/visibility.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>

using namespace g1_spatial_memory;

namespace {
struct Fixture {
    static constexpr std::uint32_t side=7, step=16;
    std::vector<std::uint8_t> bytes=std::vector<std::uint8_t>(side*step);
    DepthView view{bytes.data(),bytes.size(),side,side,step,DepthFormat::U16,false,.001,100.,100.,3.,3.};
    RegisteredBodyMask mask{true,true,{{{.5,0,.5},.12}}};
    DepthLimits limits;
    void put(int col,int row,unsigned mm) {
        auto *p=bytes.data()+row*step+col*2;
        p[0]=(mm>>(view.big_endian?8:0))&255;
        p[1]=(mm>>(view.big_endian?0:8))&255;
    }
    void fill(unsigned mm) {
        for (unsigned row=0;row<side;++row)
            for (unsigned col=0;col<side;++col) put(col,row,mm);
    }
    Evidence test(Vec3 p={0,0,1}) const {
        return DepthVisibility(view,limits,mask).classify(p);
    }
};
}

int main() {
    Fixture f;
    f.fill(1000);
    assert(f.test()==Evidence::Hit);
    f.fill(450);
    assert(f.test()==Evidence::Occluded);
    f.fill(1800);
    assert(f.test()==Evidence::Passes);
    f.put(2,2,0);
    assert(f.test()==Evidence::Unknown);
    f.put(2,2,700);
    assert(f.test()==Evidence::Unknown);
    f.put(2,2,1760);
    assert(f.test()==Evidence::Unknown);
    f.fill(1800);
    assert(f.test({.0048,0,1})==Evidence::Unknown); // grazing the edge of the qualified beam
    assert(f.test({-.03,0,1})==Evidence::Unknown);  // edge without a full patch
    assert(f.test({0,0,-1})==Evidence::Unknown);
    assert(f.test({0,0,std::numeric_limits<double>::quiet_NaN()})==Evidence::Unknown);
    f.mask.spheres={{{0,0,.5},.05}};
    assert(f.test()==Evidence::Occluded);
    assert(f.mask.contains({.04,0,.5}) && !f.mask.contains({.051,0,.5}));
    f.mask.spheres={{{.052,0,.5},.05}};
    assert(f.test()==Evidence::Occluded); // padded sphere vetoes a nearly tangent ray
    f.mask.spheres={{{0,0,1.5},.05}};
    assert(f.test()==Evidence::Unknown); // measured return would lie behind the robot
    f.mask.spheres={{{0,0,2.5},.05}};
    assert(f.test()==Evidence::Passes);  // robot lies strictly behind the depth return
    f.mask.valid=false;
    assert(f.test()==Evidence::Unknown);
    f.mask.valid=true;
    f.mask.configured=false;
    assert(f.test()==Evidence::Unknown);
    f.mask.configured=true;
    f.mask.spheres.clear();
    assert(f.test()==Evidence::Unknown);
    f.mask.spheres={{{1,0,.5},-.01}};
    assert(f.test()==Evidence::Unknown);
    f.mask.spheres={{{1,0,.5},.05}};
    f.view.big_endian=true;
    f.fill(1000);
    assert(f.test()==Evidence::Hit);
    --f.view.size;
    assert(f.test()==Evidence::Unknown);
    ++f.view.size;
    f.view.scale_m=0;
    assert(f.test()==Evidence::Unknown);
    f.view.scale_m=.001;
    f.view.fx=-1;
    assert(f.test()==Evidence::Unknown);
    f.view.fx=100.;
    f.limits.lateral_error_m=f.limits.coverage_m;
    assert(f.test()==Evidence::Unknown);
    f.limits=DepthLimits{};
    std::vector<std::uint8_t> floats(7*7*4);
    f.view={floats.data(),floats.size(),7,7,28,DepthFormat::Float32,false,1.,100.,100.,3.,3.};
    for (bool big : {false,true}) {
        f.view.big_endian=big;
        for (unsigned i=0;i<49;++i) {
            floats[4*i+0]=big?0x3f:0; floats[4*i+1]=big?0x80:0;
            floats[4*i+2]=big?0:0x80; floats[4*i+3]=big?0:0x3f;
        }
        assert(f.test()==Evidence::Hit);
        const auto middle=4*(3*7+3);
        floats[middle+(big?0:3)]=0x7f; floats[middle+(big?1:2)]=0xc0;
        assert(f.test()==Evidence::Unknown);
    }
    std::cout << "depth visibility, body shadow, data layout and uncertainty checks passed\n";
}
