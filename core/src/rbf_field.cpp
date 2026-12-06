#include "hivemorph/rbf_field.hpp"
#include <algorithm>
#include <cmath>

namespace hivemorph {
namespace {
bool vec_valid(const Vec3d& v, double bound) noexcept {
    for (double x : v) if (!std::isfinite(x) || std::abs(x)>bound) return false;
    return true;
}
double med(std::array<double,kMaxAnchors> a, std::size_t n) noexcept {
    if (!n) return 0.;
    std::sort(a.begin(), a.begin()+n);
    return n%2 ? a[n/2] : (a[n/2-1]+a[n/2])/2.;
}
}
bool cholesky(const AnchorMatrix& m, std::size_t n, AnchorMatrix& l) noexcept {
    if (n>kMaxAnchors) return false;
    l = {};
    for (std::size_t i=0;i<n;++i) for (std::size_t j=0;j<=i;++j) {
        if (!std::isfinite(m[i][j]) || !std::isfinite(m[j][i]) ||
            std::abs(m[i][j]-m[j][i])>1e-10) return false;
        double x=m[i][j];
        for (std::size_t k=0;k<j;++k) x-=l[i][k]*l[j][k];
        if (i==j) { if (!std::isfinite(x) || x<=0.) return false; l[i][j]=std::sqrt(x); }
        else { l[i][j]=x/l[j][j]; if (!std::isfinite(l[i][j])) return false; }
    }
    return true;
}
bool RbfField::valid() const noexcept {
    const auto& c=config_;
    return vec_valid(c.sigma, 1000.) && c.sigma[0]>=1e-6 && c.sigma[1]>=1e-6 && c.sigma[2]>=1e-6 &&
        std::isfinite(c.length_space) && c.length_space>=.01 && c.length_space<=1000. &&
        std::isfinite(c.length_time) && c.length_time>=.01 && c.length_time<=1000. &&
        std::isfinite(c.signal_std) && c.signal_std>=1e-6 && c.signal_std<=100. &&
        std::isfinite(c.jitter) && c.jitter>=1e-12 && c.jitter<=1. &&
        std::isfinite(c.max_age) && c.max_age>0 && c.max_age<=1e6 &&
        std::isfinite(c.max_distance) && c.max_distance>0 && c.max_distance<=1e6 &&
        std::isfinite(c.advection_scale_s) && c.advection_scale_s>=0 && c.advection_scale_s<=10.;
}
void RbfField::reset() noexcept { anchors_={}; count_=0; }
bool RbfField::anchor(std::size_t index, RbfAnchorView& out) const noexcept {
    if (index>=count_) return false;
    const auto& a=anchors_[index];
    RbfAnchorView view{a.owner,a.position,a.residual,a.t,a.gamma,a.valid_axis};
    for (std::size_t axis=0;axis<3;++axis) if (!view.valid_axis[axis]) view.residual[axis]=0.;
    out=view; return true;
}
bool RbfField::erase_owner(std::size_t owner) noexcept {
    if (owner>=kMaxFieldNodes) return false;
    std::size_t retained=0;
    for (std::size_t i=0;i<count_;++i) if (anchors_[i].owner!=owner) anchors_[retained++]=anchors_[i];
    count_=retained;
    return true;
}
bool RbfField::erase_owner_axis(std::size_t owner, std::size_t axis) noexcept {
    if (owner>=kMaxFieldNodes || axis>=3) return false;
    std::size_t retained=0;
    for (std::size_t i=0;i<count_;++i) {
        auto a=anchors_[i];
        if (a.owner==owner) a.valid_axis[axis]=false;
        if (a.valid_axis[0] || a.valid_axis[1] || a.valid_axis[2]) anchors_[retained++]=a;
    }
    count_=retained; return true;
}
bool RbfField::add(std::size_t owner, const Vec3d& pos, double t, const Vec3d& r, double gamma) noexcept {
    return add_masked(owner,pos,t,r,gamma,{true,true,true});
}
bool RbfField::add_masked(std::size_t owner, const Vec3d& pos, double t, const Vec3d& r, double gamma,
                          const std::array<bool,3>& valid_axis) noexcept {
    if (!valid() || owner>=kMaxFieldNodes || !vec_valid(pos,1e4) || !vec_valid(r,1000.) ||
        !std::isfinite(t) || std::abs(t)>1e9 || !std::isfinite(gamma) || gamma<1e-6 || gamma>1. ||
        (!valid_axis[0] && !valid_axis[1] && !valid_axis[2]) || (count_ && t<anchors_[count_-1].t)) return false;
    std::size_t remain=0;
    for (std::size_t i=0;i<count_;++i) if (t-anchors_[i].t<=config_.max_age) anchors_[remain++]=anchors_[i];
    count_=remain;
    if (count_==kMaxAnchors) {
        for (std::size_t i=1;i<count_;++i) anchors_[i-1]=anchors_[i];
        --count_;
    }
    anchors_[count_++] = Anchor{owner,pos,r,t,gamma,valid_axis};
    return true;
}
bool RbfField::predict(std::size_t exclude, const Vec3d& p, double t, RbfPrediction& out) const noexcept {
    if (!valid() || exclude>=kMaxFieldNodes || !vec_valid(p,1e4) || !std::isfinite(t) || std::abs(t)>1e9)
        return false;
    std::array<std::size_t,kMaxAnchors> ids{};
    std::size_t n=0;
    for (std::size_t i=0;i<count_;++i) {
        const auto& a=anchors_[i];
        if (a.owner==exclude || a.t>t || t-a.t>config_.max_age) continue;
        double d2=0.; for (std::size_t j=0;j<3;++j) d2+=(p[j]-a.position[j])*(p[j]-a.position[j]);
        if (d2<=config_.max_distance*config_.max_distance) ids[n++]=i;
    }
    RbfPrediction result{}; result.used=n;
    const double sf2=config_.signal_std*config_.signal_std;
    Vec3d advection{};
    for (std::size_t a=0;a<3;++a) {
        std::array<double,kMaxAnchors> vals{}; std::size_t count=0;
        for (std::size_t i=0;i<n;++i) if (anchors_[ids[i]].valid_axis[a]) vals[count++]=anchors_[ids[i]].residual[a];
        advection[a]=std::clamp(med(vals,count)*config_.advection_scale_s,-10.,10.);
    }
    auto kernel=[&](const Vec3d& p1,double t1,const Vec3d& p2,double t2) noexcept {
        double d=0., dt=t1-t2;
        for (std::size_t a=0;a<3;++a) { double x=p1[a]-p2[a]-advection[a]*dt; d+=x*x; }
        return sf2*std::exp(-d/(2*config_.length_space*config_.length_space)-dt*dt/(2*config_.length_time*config_.length_time));
    };
    for (std::size_t axis=0;axis<3;++axis) {
        std::array<std::size_t,kMaxAnchors> selected{}; std::size_t count=0;
        for (std::size_t i=0;i<n;++i) if (anchors_[ids[i]].valid_axis[axis]) selected[count++]=ids[i];
        result.used_axis[axis]=count;
        // gamma 1 denotes a connected, accepted (not scout-capped) sample;
        // it is a heuristic, not an authentication or Byzantine guarantee.
        for (std::size_t i=0;i<count;++i)
            if (anchors_[selected[i]].gamma>=1. && t-anchors_[selected[i]].t<=2.)
                ++result.recent_validated_axis[axis];
        if (!count) { result.variance[axis]=sf2; continue; }
        AnchorMatrix matrix{},l{}; std::array<double,kMaxAnchors> kv{};
        for (std::size_t i=0;i<count;++i) {
            const auto& a=anchors_[selected[i]];
            kv[i]=kernel(p,t,a.position,a.t);
            for (std::size_t j=0;j<=i;++j) {
                const auto& b=anchors_[selected[j]];
                matrix[i][j]=matrix[j][i]=kernel(a.position,a.t,b.position,b.t);
            }
            matrix[i][i]+=config_.sigma[axis]*config_.sigma[axis]/a.gamma+config_.jitter;
        }
        if (!cholesky(matrix,count,l)) return false;
        std::array<double,kMaxAnchors> y{},b{},alpha{};
        for (std::size_t i=0;i<count;++i) {
            double v=kv[i], r=anchors_[selected[i]].residual[axis];
            for (std::size_t j=0;j<i;++j) { v-=l[i][j]*y[j]; r-=l[i][j]*b[j]; }
            y[i]=v/l[i][i]; b[i]=r/l[i][i];
        }
        for (std::size_t i=count;i-- > 0;) {
            double v=b[i]; for (std::size_t j=i+1;j<count;++j) v-=l[j][i]*alpha[j];
            alpha[i]=v/l[i][i];
        }
        double mean=0., variance=sf2;
        for (std::size_t i=0;i<count;++i) { mean+=kv[i]*alpha[i]; variance-=y[i]*y[i]; }
        if (!std::isfinite(mean) || !std::isfinite(variance) || variance < -1e-8) return false;
        result.mean[axis]=mean; result.variance[axis]=std::max(0.,variance);
    }
    out=result; return true;
}
}
