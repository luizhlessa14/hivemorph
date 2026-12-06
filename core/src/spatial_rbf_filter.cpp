#include "hivemorph/spatial_rbf_filter.hpp"
#include "hivemorph/spatial_diagnostics.hpp"
#include <algorithm>
#include <cmath>

namespace hivemorph {
SpatialRbfFilter::SpatialRbfFilter(const HybridConfig& c) noexcept
    : config_(c), spectral_(c.nodes,c.window,c.sigma,c.c_tw,.5,2.,3.),
      z_spectral_(c.nodes,c.window,{c.sigma[2],c.sigma[2],c.sigma[2]},c.c_tw,.5,2.,3.), field_(c.field) {}
bool SpatialRbfFilter::valid() const noexcept {
    const auto& c=config_;
    return c.window<=kMaxHybridWindow && spectral_.valid() && field_.valid() &&
        std::isfinite(c.length) && c.length>=.01 && c.length<=1000 &&
        std::isfinite(c.radius) && c.radius>0 && c.radius<=10000 &&
        std::isfinite(c.min_degree) && c.min_degree>0 && c.min_degree<=kMaxDrones &&
        std::isfinite(c.max_energy) && c.max_energy>0 && c.max_energy<=2 &&
        std::isfinite(c.max_divergence) && c.max_divergence>0 && c.max_divergence<=100 &&
        std::isfinite(c.max_innovation) && c.max_innovation>0 && c.max_innovation<=100;
}
void SpatialRbfFilter::reset() noexcept { spectral_.reset(); z_spectral_.reset(); field_.reset(); scout_pending_={}; risk_count_={}; has_time_=false; last_time_=0.; }
bool SpatialRbfFilter::predict(std::size_t owner,const Vec3d& pos,double t,RbfPrediction& out) const noexcept {
    return owner<config_.nodes && field_.predict(owner,pos,t,out);
}
int SpatialRbfFilter::update(const Vec3d* p,const Vec3d* r,const bool* fault,
                             std::size_t count,double t,HybridResult& out) noexcept {
    if (!valid() || !p || !r || !fault || count!=config_.nodes || !std::isfinite(t) ||
        std::abs(t)>1e9 || (has_time_ && t<=last_time_)) return -1;
    for (std::size_t i=0;i<count;++i) for (std::size_t a=0;a<3;++a)
        if (!std::isfinite(p[i][a]) || std::abs(p[i][a])>1e4 ||
            !std::isfinite(r[i][a]) || std::abs(r[i][a])>1000) return -1;
    // Transactional update: a failure anywhere leaves field, history and output
    // unchanged. Fixed-size copy and all temporaries reside on the stack.
    SpatialRbfFilter next=*this;
    HybridResult result{};
    int status=next.apply(p,r,fault,count,t,result);
    if (status<0) return -1;
    *this=next; out=result;
    return status;
}
int SpatialRbfFilter::apply(const Vec3d* p,const Vec3d* r,const bool* fault,
                            std::size_t n,double t,HybridResult& out) noexcept {
    // Remove invalid historical Z before *any* LODO prediction this column.
    if (config_.mask_fault_z) for (std::size_t i=0;i<n;++i)
        if (fault[i] && !field_.erase_owner_axis(i,2)) return -1;
    std::array<Vec3d,kMaxDrones> standardized{};
    std::array<double,3*kMaxDrones> spectral_input{};
    for (std::size_t i=0;i<n;++i) {
        RbfPrediction q{};
        if (!field_.predict(i,p[i],t,q)) return -1;
        out.prediction[i]=q.mean; out.variance[i]=q.variance; out.local_fault[i]=fault[i];
        for (std::size_t a=0;a<3;++a) {
            const double denom=std::sqrt(q.variance[a]+config_.sigma[a]*config_.sigma[a]);
            standardized[i][a]=(config_.mask_fault_z && fault[i] && a==2) ? 0. : (r[i][a]-q.mean[a])/denom;
            // SpectralFilter standardizes by sigma; preserve its existing API.
            spectral_input[3*i+a]=standardized[i][a]*config_.sigma[a];
            out.innovation[i][a]=standardized[i][a];
        }
    }
    // With Z masking, the unused third main-filter channel repeats observed Y;
    // the independent Z filter only receives complete, valid Z columns.
    bool z_ready = true;
    std::array<double,3*kMaxDrones> z_input{};
    if (config_.mask_fault_z) for (std::size_t i=0;i<n;++i) {
        if (fault[i]) z_ready=false;
        spectral_input[3*i+2]=standardized[i][1]*config_.sigma[2];
        for (std::size_t a=0;a<3;++a) z_input[3*i+a]=standardized[i][2]*config_.sigma[2];
    }
    SpectralModes modes{};
    const int status=spectral_.update(spectral_input.data(),n*3,out.spectral,&modes);
    if (status<0) return -1;
    if (config_.mask_fault_z) {
        SpectralResult zr{}; SpectralModes zm{};
        if (!z_ready) { z_spectral_.reset(); z_ready=false; }
        else {
            const int zs=z_spectral_.update(z_input.data(),n*3,zr,&zm);
            if (zs<0) return -1;
            z_ready=zs==1;
        }
        out.spectral.largest[2]=zr.largest[0]; out.spectral.critical[2]=zr.critical[0];
        out.spectral.ipr[2]=zr.ipr[0]; out.spectral.effective[2]=zr.effective[0];
        modes.eigenvalues[2]=zm.eigenvalues[0]; modes.modes[2]=zm.modes[0];
    }
    out.samples=out.spectral.samples;
    std::array<double,kMaxDrones> z{}, basis{}; basis[0]=1.;
    SpatialResult geometry{};
    if (!spatial_diagnostics(n,p,basis.data(),z.data(),config_.length,config_.radius,config_.min_degree,geometry)) return -1;
    out.degree=geometry.degree;
    for (std::size_t i=0;i<n;++i) if (geometry.gamma[i]<=.35) scout_pending_[i]=true;
    std::array<bool,kMaxDrones> mode_risk{}, peeled{};
    for (std::size_t a=0;a<3;++a) {
        for (std::size_t i=0;i<n;++i) z[i]=standardized[i][a];
        SpatialResult base{};
        const bool graph_ok = config_.robust_divergence
            ? spatial_diagnostics_robust(n,p,basis.data(),z.data(),config_.length,config_.radius,config_.min_degree,base)
            : spatial_diagnostics(n,p,basis.data(),z.data(),config_.length,config_.radius,config_.min_degree,base);
        if (!graph_ok) return -1;
        for (std::size_t i=0;i<n;++i) out.divergence[i][a]=base.divergence[i];
        if (status==0 || (a==2 && !z_ready)) continue;
        for (std::size_t k=0;k<n;++k) {
            SpatialResult graph{};
            if (!spatial_diagnostics(n,p,modes.modes[a][k].data(),z.data(),config_.length,config_.radius,config_.min_degree,graph)) return -1;
            out.eigenvalues[a][k]=modes.eigenvalues[a][k]; out.dirichlet[a][k]=graph.dirichlet;
            if (modes.eigenvalues[a][k]<=out.spectral.critical[a]) continue;
            double participation=0., supported=0.;
            for (std::size_t i=0;i<n;++i) {
                double sq=modes.modes[a][k][i]*modes.modes[a][k][i];
                participation+=sq*sq; if (geometry.degree[i]>0.) supported+=sq;
            }
            if (supported<.5) out.regime[a][k]=SpatialMode::unsupported;
            else if (participation>0. && 1./participation<=2.) out.regime[a][k]=SpatialMode::localized;
            else if (graph.dirichlet<=config_.max_energy) out.regime[a][k]=SpatialMode::smooth;
            else out.regime[a][k]=SpatialMode::rough;
            if (a<2 && (out.regime[a][k]==SpatialMode::rough || out.regime[a][k]==SpatialMode::localized)) {
                if (config_.robust_divergence) {
                    PeelingResult pr{};
                    if (!peel_spatial_mode(n,p,modes.modes[a][k].data(),z.data(),config_.length,config_.radius,
                                           config_.min_degree,config_.max_energy,config_.max_divergence,
                                           config_.max_innovation,peeled,pr)) return -1;
                    peeled=pr.removed;
                } else for (std::size_t i=0;i<n;++i)
                    if (modes.modes[a][k][i]*modes.modes[a][k][i] >= .5/static_cast<double>(n)) mode_risk[i]=true;
            }
        }
    }
    for (std::size_t i=0;i<n;++i) {
        bool suspicious=config_.robust_divergence && peeled[i];
        // XY only. A local rotor Z fault must not become an XY accusation.
        for (std::size_t a=0;a<2;++a)
            suspicious |= mode_risk[i] && geometry.degree[i]>0. && std::abs(standardized[i][a])>config_.max_innovation &&
                          out.divergence[i][a]>config_.max_divergence;
        if (scout_pending_[i] && geometry.degree[i]>0.) {
            bool observed=false, consistent=false;
            for (std::size_t j=0;j<n;++j) if (i!=j && !fault[j] && geometry.degree[j]>0.) {
                double d2=0., difference=0.;
                for (std::size_t a=0;a<3;++a) {
                    double d=p[i][a]-p[j][a]; d2+=d*d;
                    if (config_.mask_fault_z && a==2 && (fault[i] || fault[j])) continue;
                    double scale=std::sqrt(2.*config_.sigma[a]*config_.sigma[a]+out.variance[i][a]+out.variance[j][a]);
                    difference=std::max(difference,std::abs(r[i][a]-r[j][a])/scale);
                }
                if (d2<=config_.radius*config_.radius) { observed=true; consistent |= difference<=config_.max_divergence; }
            }
            if (observed && consistent) scout_pending_[i]=false;
            else if (observed) suspicious=true;
        }
        if (config_.robust_divergence) {
            risk_count_[i]=suspicious ? static_cast<unsigned char>(std::min(2, int(risk_count_[i])+1)) : 0;
            suspicious=risk_count_[i]>=2;
        }
        out.pending_scout[i]=scout_pending_[i]; out.suspicious[i]=suspicious;
        out.gamma[i]=(peeled[i] || suspicious || (!config_.mask_fault_z && fault[i]) || status==0) ? 0. : (scout_pending_[i] ? .35 : 1.);
    }
    // Invalidate previously admitted samples after independent contradiction or
    // local actuator suspicion. No within-batch sample validates itself.
    for (std::size_t i=0;i<n;++i)
        if (out.suspicious[i] || (!config_.mask_fault_z && fault[i])) {
            if (!field_.erase_owner(i)) return -1;
        } else if (config_.mask_fault_z && fault[i] && !field_.erase_owner_axis(i,2)) return -1;
    for (std::size_t i=0;i<n;++i)
        if (out.gamma[i]>0. && !field_.add_masked(i,p[i],t,r[i],out.gamma[i],
                                                  {true,true,!config_.mask_fault_z || !fault[i]})) return -1;
    out.anchors=field_.size(); has_time_=true; last_time_=t;
    return status;
}
}
