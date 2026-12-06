#include "hivemorph/spectral_filter.hpp"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>

using namespace hivemorph;
void check(bool value, const char* what) { if (!value) { std::cerr << what << '\n'; std::exit(1); } }
int main() {
    SpectralMatrix m{}, vectors{};
    std::array<double,kMaxDrones> eig{};
    m[0][0]=2.; m[0][1]=m[1][0]=1.; m[1][1]=2.;
    check(jacobi_symmetric(m,2,eig,vectors),"jacobi convergence");
    check(std::abs(eig[0]-3.)<1e-10 && std::abs(eig[1]-1.)<1e-10,"jacobi eigenvalues");
    check(std::abs(vectors[0][0]*vectors[0][0]+vectors[1][0]*vectors[1][0]-1.)<1e-12,"eigenvector normalization");
    constexpr size_t n=8, t=64;
    SpectralFilter f(n,t,{1.,1.,1.},2.,.5,2.,3.);
    check(f.valid(),"configuration");
    SpectralResult out{};
    std::array<double,n*3> sample{};
    std::mt19937 rng(42); std::normal_distribution<double> noise(0.,1.);
    for (size_t k=0;k<t;++k) {
        for (auto& v:sample) v=noise(rng);
        check(f.update(sample.data(),sample.size(),out)==(k+1==t?1:0),"warmup");
    }
    for (size_t a=0;a<3;++a) check(out.largest[a] < out.critical[a] && out.wind[a]==0.,"gaussian bulk");
    f.reset();
    for (size_t k=0;k<t;++k) {
        for (size_t i=0;i<n;++i) { sample[3*i]=3.; sample[3*i+1]=0.; sample[3*i+2]=0.; }
        check(f.update(sample.data(),sample.size(),out)>=0,"constant update");
    }
    const double expected=3.*(1.-out.critical[0]/72.);
    check(std::abs(out.wind[0]-expected)<1e-10,"constant shrinkage formula");
    check(std::abs(out.effective[0]-8.)<1e-9,"collective participation");
    f.reset();
    for (size_t k=0;k<t;++k) {
        for (size_t i=0;i<n;++i) { sample[3*i]=0.; sample[3*i+1]=0.; sample[3*i+2]=i==3?10.:0.; }
        check(f.update(sample.data(),sample.size(),out)>=0,"local update");
    }
    check(std::abs(out.ipr[2]-1.)<1e-9 && out.local_fault[3]>.99 && out.anomaly[3]==0.,"local z fault");
    f.reset();
    for (size_t k=0;k<t+20;++k) {
        for (size_t i=0;i<n;++i) { sample[3*i]=(i==3?-3.:3.); sample[3*i+1]=(i==3?-3.:3.); sample[3*i+2]=0.; }
        check(f.update(sample.data(),sample.size(),out)>=0,"sign flip update");
    }
    check(out.anomaly[3]>.5 && out.wind[0]>0.,"sign inversion");
    std::array<std::array<double, n*3>,128> dense{};
    for (auto& row : dense) for (auto& x : row) x = noise(rng);
    f.reset();
    for (size_t i=0; i<t; ++i) check(f.update(dense[i].data(), n*3, out)>=0, "timing warmup");
    const auto start=std::chrono::steady_clock::now();
    for (int i=0;i<1000;++i) check(f.update(dense[i%128].data(),n*3,out)==1,"timing update");
    auto micros=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/1000.;
    std::cout << "spectral tick N=8 T=64 mean us: " << micros << '\n';
    return 0;
}
