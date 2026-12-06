#include "hivemorph/spatial_diagnostics.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <new>

namespace { std::atomic<std::size_t> allocations{0}; }
void* operator new(std::size_t n) { ++allocations; if (void* p=std::malloc(n)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
using namespace hivemorph;
int main() {
    std::array<Vec3d, kMaxDrones> p{};
    std::array<double,kMaxDrones> v{}, z{};
    p[0]={0,0,0}; p[1]={0,0,0}; p[2]={0,0,0}; p[3]={20,0,0};
    for (int i=0;i<4;++i) { v[i]=.5; z[i]=1.; }
    SpatialResult r{};
    if (!spatial_diagnostics(4,p.data(),v.data(),z.data(),1,5,.01,r) ||
        r.dirichlet>1e-12 || r.gamma[3]>.35 || r.degree[3]!=0 || r.divergence[0]>1e-12) return 1;
    // Equal-distance neighborhood: one extreme peer must not drag the
    // weighted-median center of another otherwise-consistent peer.
    p[3]={0,0,0}; z[0]=z[1]=z[2]=0.; z[3]=100.;
    SpatialResult robust{};
    if (!spatial_diagnostics_robust(4,p.data(),v.data(),z.data(),1,5,.01,robust) ||
        robust.divergence[0]!=0. || robust.divergence[3]!=100.) return 9;
    // Peeling stops as soon as the attacker is removed and the restricted
    // mode becomes smooth. No heap is used in the routine itself.
    const double scale=std::sqrt(12.);
    v[0]=v[1]=v[2]=1./scale; v[3]=-3./scale;
    std::array<bool,kMaxDrones> none{}; PeelingResult peeled{};
    auto peel_before=allocations.load();
    if (!peel_spatial_mode(4,p.data(),v.data(),z.data(),1,5,.01,.35,3,3,none,peeled) ||
        !peeled.removed[3] || peeled.removed[0] || peeled.removed[1] || peeled.removed[2] ||
        peeled.initial_energy<=.35 || peeled.final_energy>1e-12 || allocations.load()!=peel_before) return 10;
    r.dirichlet=123;
    if (spatial_diagnostics(4,p.data(),v.data(),z.data(),0,5,.01,r) || r.dirichlet!=123) return 2;
    for (std::size_t i=0;i<32;++i) { p[i]={i*.01,0,0}; v[i]=1/std::sqrt(32.); z[i]=std::sin(i); }
    std::array<double,4000> samples{};
    auto before=allocations.load(); double checksum=0.;
    for (int i=0;i<4100;++i) {
        auto a=std::chrono::steady_clock::now();
        if (!spatial_diagnostics(32,p.data(),v.data(),z.data(),1,5,.01,r)) return 3;
        auto b=std::chrono::steady_clock::now();
        checksum+=r.divergence[0];
        if (i>=100) samples[i-100]=std::chrono::duration<double,std::micro>(b-a).count();
    }
    if (allocations.load()!=before) return 4;
    double mean=0.; for (double t:samples) mean+=t; mean/=samples.size();
    std::sort(samples.begin(),samples.end());
    std::cout << "spatial graph n=32 mean " << mean << " us p99 " << samples[3959]
              << " us; new calls 0; checksum " << checksum << '\n';
    // Joint spectral eigenmode export plus one spatial evaluation per axis.
    // This is not yet the hybrid classifier, RBF or full pipeline.
    constexpr std::size_t n=8, window=64;
    SpectralFilter f(n,window,{1.,1.,1.},2.,.5,2.,3.);
    SpectralResult sr{}; SpectralModes modes{};
    std::array<std::array<double,n*3>,128> inputs{};
    for (std::size_t t=0;t<inputs.size();++t)
        for (std::size_t i=0;i<n*3;++i)
            inputs[t][i]=std::sin(t*.371+i*.731)+.3*std::cos(t*.127*(i+1));
    for (std::size_t i=0;i<window;++i)
        if (f.update(inputs[i].data(),n*3,sr,&modes)<0) return 5;
    before=allocations.load();
    for (int i=0;i<4100;++i) {
        auto a=std::chrono::steady_clock::now();
        if (f.update(inputs[i%128].data(),n*3,sr,&modes)!=1) return 6;
        for (std::size_t axis=0;axis<3;++axis)
            if (!spatial_diagnostics(n,p.data(),modes.modes[axis][0].data(),z.data(),1,5,.01,r)) return 7;
        auto b=std::chrono::steady_clock::now(); checksum+=r.dirichlet;
        if (i>=100) samples[i-100]=std::chrono::duration<double,std::micro>(b-a).count();
    }
    if (allocations.load()!=before) return 8;
    mean=0.; for (double t:samples) mean+=t; mean/=samples.size(); std::sort(samples.begin(),samples.end());
    std::cout << "spectral plus 3 leading graph modes n=8 t=64 mean " << mean << " us p99 "
              << samples[3959] << " us; new calls 0; checksum " << checksum << '\n';
}
