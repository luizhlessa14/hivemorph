#include "hivemorph/spatial_rbf_filter.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <new>
namespace { std::atomic<std::size_t> allocations{0}; std::atomic<bool> tracking{false}; }
#ifdef HM_WRAP_ALLOC
extern "C" void* __real_malloc(std::size_t);
extern "C" void* __real_calloc(std::size_t, std::size_t);
extern "C" void* __real_realloc(void*, std::size_t);
extern "C" void* __wrap_malloc(std::size_t n) { if (tracking) ++allocations; return __real_malloc(n); }
extern "C" void* __wrap_calloc(std::size_t n, std::size_t s) { if (tracking) ++allocations; return __real_calloc(n,s); }
extern "C" void* __wrap_realloc(void* p, std::size_t n) { if (tracking) ++allocations; return __real_realloc(p,n); }
#endif
void* operator new(std::size_t n) { ++allocations; if (void* p=std::malloc(n)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
using namespace hivemorph;
int main() {
    HybridConfig c{}; c.nodes=4; c.window=2; c.sigma={.1,.1,.1}; c.field.sigma=c.sigma;
    SpatialRbfFilter f(c);
    if (!f.valid()) return 1;
    std::array<Vec3d,32> p{}, r{}; std::array<bool,32> fault{};
    for (std::size_t i=0;i<4;++i) p[i]={i*.1,0,0};
    r[0]={20,0,0}; HybridResult o{};
    if (f.update(p.data(),r.data(),fault.data(),4,0,o)!=0 ||
        f.update(p.data(),r.data(),fault.data(),4,.1,o)!=1) return 2;
    if (o.regime[0][0]!=SpatialMode::localized || !o.suspicious[0] || o.gamma[0]!=0.) return 3;
    RbfPrediction q{};
    if (!f.predict(1,p[0],.1,q) || q.used!=2 || o.anchors!=3) return 4; // attacker and warmup excluded
    if (f.update(p.data(),r.data(),fault.data(),4,.1,o)!=-1 || o.samples!=2) return 5;

    c.nodes=8; c.window=16; c.mask_fault_z=true; c.robust_divergence=true; SpatialRbfFilter bench(c);
    for (std::size_t i=0;i<8;++i) { p[i]={i*.15,0,0}; r[i]={.05,.01,0}; }
    for (int i=0;i<100;++i) if (bench.update(p.data(),r.data(),fault.data(),8,i*.01,o)<0) return 6;
    std::array<double,1000> timing{}; auto before=allocations.load(); double sum=0.;
    tracking=true;
    for (int i=0;i<1000;++i) {
        auto start=std::chrono::steady_clock::now();
        if (bench.update(p.data(),r.data(),fault.data(),8,(i+100)*.01,o)!=1 ||
            !bench.predict(0,p[0],(i+100)*.01+.2,q)) return 7;
        auto end=std::chrono::steady_clock::now();
        timing[i]=std::chrono::duration<double,std::micro>(end-start).count(); sum+=o.prediction[0][0];
    }
    tracking=false;
    if (allocations.load()!=before || o.anchors!=48) return 8;
    double mean=0; for (double x:timing) mean+=x; mean/=timing.size();
    std::sort(timing.begin(),timing.end());
    std::cout << "Masked robust hybrid update + lookahead predict N=8 T=16 anchors=48, mean " << mean << " us, p99 " << timing[989]
              << " us; tracked allocation calls 0; checksum " << sum << '\n';
    // Exercise actual peeling, not only benign input, under the allocation wrappers.
    c.nodes=4; c.window=2; SpatialRbfFilter attacked(c);
    for (std::size_t i=0;i<4;++i) { p[i]={0,0,0}; r[i]={0,0,0}; fault[i]=false; }
    r[3]={30,0,0};
    if (attacked.update(p.data(),r.data(),fault.data(),4,0.,o)!=0 ||
        attacked.update(p.data(),r.data(),fault.data(),4,.1,o)!=1 ||
        o.gamma[3]!=0. || o.suspicious[3] || o.anchors!=3) return 9;
    before=allocations.load(); tracking=true;
    for (int i=0;i<100;++i) {
        if (attacked.update(p.data(),r.data(),fault.data(),4,(i+2)*.1,o)!=1 ||
            o.gamma[3]!=0. || !o.suspicious[3]) return 10;
    }
    tracking=false;
    if (allocations.load()!=before) return 11;
}
