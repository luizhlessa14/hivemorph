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
}
