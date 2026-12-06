#include "hivemorph/spatial_diagnostics.hpp"
#include <algorithm>
#include <cmath>

namespace hivemorph {
namespace {
struct WeightedValue { double value{}, weight{}; };
bool compute(std::size_t n, const Vec3d* positions, const double* mode,
             const double* innovation, double length, double radius,
             double min_degree, SpatialResult& out, bool robust) noexcept {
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
        std::array<WeightedValue,kMaxDrones> values{}; std::size_t count=0;
        for (std::size_t j=0;j<n;++j) {
            neighbor+=weights[i][j]*innovation[j];
            if (robust && weights[i][j]>0.) values[count++]={innovation[j],weights[i][j]};
            if (j>i && weights[i][j]>0.) {
                const double d=mode[i]/std::sqrt(result.degree[i])-mode[j]/std::sqrt(result.degree[j]);
                result.dirichlet+=weights[i][j]*d*d;
            }
        }
        double center=neighbor/result.degree[i];
        if (robust) {
            std::sort(values.begin(),values.begin()+count,[](const WeightedValue& a,const WeightedValue& b) {
                return a.value<b.value;
            });
            double weight=0.;
            for (std::size_t k=0;k<count;++k) {
                weight+=values[k].weight;
                if (weight>=result.degree[i]*.5) {
                    center=values[k].value;
                    if (k+1<count && std::abs(weight-result.degree[i]*.5)<1e-12*result.degree[i])
                        center=(center+values[k+1].value)*.5;
                    break;
                }
            }
        }
        result.divergence[i]=std::abs(innovation[i]-center);
    }
    out=result;
    return true;
}
}
bool peel_spatial_mode(std::size_t n, const Vec3d* p, const double* mode, const double* z,
                       double length, double radius, double min_degree, double max_energy,
                       double min_divergence, double min_innovation,
                       const std::array<bool,kMaxDrones>& already_removed, PeelingResult& out) noexcept {
    if (!std::isfinite(max_energy) || max_energy<=0. || max_energy>2. ||
        !std::isfinite(min_divergence) || min_divergence<0. ||
        !std::isfinite(min_innovation) || min_innovation<0.) return false;
    // Validate all inputs before compacting, even vertices already removed.
    SpatialResult validation{};
    if (!spatial_diagnostics_robust(n,p,mode,z,length,radius,min_degree,validation)) return false;
    PeelingResult result{}; result.removed=already_removed;
    bool first=true;
    for (std::size_t round=0;round<n;++round) {
        std::array<Vec3d,kMaxDrones> sub_p{};
        std::array<double,kMaxDrones> sub_v{}, sub_z{};
        std::array<std::size_t,kMaxDrones> id{};
        std::size_t count=0; double norm=0.;
        for (std::size_t i=0;i<n;++i) if (!result.removed[i]) {
            id[count]=i; sub_p[count]=p[i]; sub_v[count]=mode[i]; sub_z[count]=z[i];
            norm+=mode[i]*mode[i]; ++count;
        }
        if (count==0 || norm<1e-24) { result.final_energy=0.; break; }
        norm=std::sqrt(norm); for (std::size_t i=0;i<count;++i) sub_v[i]/=norm;
        SpatialResult graph{};
        if (!spatial_diagnostics_robust(count,sub_p.data(),sub_v.data(),sub_z.data(),length,radius,min_degree,graph)) return false;
        if (first) { result.initial_energy=graph.dirichlet; first=false; }
        result.final_energy=graph.dirichlet;
        if (graph.dirichlet<=max_energy) break;
        // Deterministic argmax, lowest original index on ties.
        std::size_t candidate=0;
        for (std::size_t i=1;i<count;++i)
            if (graph.divergence[i]>graph.divergence[candidate]) candidate=i;
        if (graph.degree[candidate]<min_degree || graph.divergence[candidate]<=min_divergence ||
            std::abs(sub_z[candidate])<=min_innovation) break;
        const auto target=id[candidate];
        std::size_t remaining_neighbors=0, removed_neighbors=0;
        for (std::size_t j=0;j<n;++j) if (j!=target) {
            double d2=0.; for (std::size_t a=0;a<3;++a) { const double d=p[target][a]-p[j][a]; d2+=d*d; }
            if (d2<=radius*radius) {
                if (result.removed[j]) ++removed_neighbors; else ++remaining_neighbors;
            }
        }
        // S_viz includes the candidate itself: floor((|S_viz|-1)/2).
        if (removed_neighbors >= remaining_neighbors/2) break;
        result.removed[target]=true;
    }
    out=result; return true;
}
bool spatial_diagnostics(std::size_t n, const Vec3d* p, const double* v, const double* z,
                         double length, double radius, double degree, SpatialResult& out) noexcept {
    return compute(n,p,v,z,length,radius,degree,out,false);
}
bool spatial_diagnostics_robust(std::size_t n, const Vec3d* p, const double* v, const double* z,
                                double length, double radius, double degree, SpatialResult& out) noexcept {
    return compute(n,p,v,z,length,radius,degree,out,true);
}
}
