#include "hivemorph/spatial_diagnostics.hpp"
#include <cmath>

namespace hivemorph {
bool spatial_diagnostics(std::size_t n, const Vec3d* positions, const double* mode,
                         const double* innovation, double length, double radius,
                         double min_degree, SpatialResult& out) noexcept {
    if (n<1 || n>kMaxDrones || !positions || !mode || !innovation ||
        !std::isfinite(length) || length<.01 || length>1000 ||
        !std::isfinite(radius) || radius<=0 || radius>10000 ||
        !std::isfinite(min_degree) || min_degree<=0 || min_degree>kMaxDrones) return false;
    double norm=0.;
    for (std::size_t i=0;i<n;++i) {
        if (!std::isfinite(mode[i]) || std::abs(mode[i])>1 ||
            !std::isfinite(innovation[i]) || std::abs(innovation[i])>1e6) return false;
        norm+=mode[i]*mode[i];
        for (double x:positions[i]) if (!std::isfinite(x) || std::abs(x)>1e4) return false;
    }
    if (std::abs(norm-1.)>1e-6) return false;
    SpectralMatrix weights{};
    SpatialResult result{};
    for (std::size_t i=0;i<n;++i) for (std::size_t j=i+1;j<n;++j) {
        double d2=0.;
        for (std::size_t axis=0;axis<3;++axis) {
            const double d=positions[i][axis]-positions[j][axis]; d2+=d*d;
        }
        if (d2>radius*radius) continue;
        const double w=std::exp(-d2/(2*length*length));
        weights[i][j]=weights[j][i]=w;
        result.degree[i]+=w; result.degree[j]+=w;
    }
    // Iterative weighted core pruning: a removed vertex can make its
    // neighbors isolated too. At most n rounds; fixed storage.
    std::array<bool,kMaxDrones> isolated{};
    for (std::size_t round=0;round<n;++round) {
        bool changed=false;
        for (std::size_t i=0;i<n;++i)
            if (!isolated[i] && result.degree[i]<min_degree) { isolated[i]=true; changed=true; }
        if (!changed) break;
        result.degree={};
        for (std::size_t i=0;i<n;++i) for (std::size_t j=0;j<n;++j) {
            if (isolated[i] || isolated[j]) weights[i][j]=0.;
            result.degree[i]+=weights[i][j];
        }
    }
    for (std::size_t i=0;i<n;++i) {
        if (result.degree[i]<=0.) { result.gamma[i]=.35; continue; }
        result.gamma[i]=1.;
        double neighbor=0.;
        for (std::size_t j=0;j<n;++j) {
            neighbor+=weights[i][j]*innovation[j];
            if (j>i && weights[i][j]>0.) {
                const double d=mode[i]/std::sqrt(result.degree[i])-mode[j]/std::sqrt(result.degree[j]);
                result.dirichlet+=weights[i][j]*d*d;
            }
        }
        result.divergence[i]=std::abs(innovation[i]-neighbor/result.degree[i]);
    }
    out=result;
    return true;
}
}
