#include "hivemorph/spectral_filter.hpp"
#include <algorithm>
#include <cmath>

namespace hivemorph {
namespace {
double median(std::array<double, kMaxDrones> x, std::size_t n) noexcept {
    std::sort(x.begin(), x.begin() + n);
    return n % 2 ? x[n/2] : (x[n/2-1]+x[n/2])/2.;
}
}

bool jacobi_symmetric(const SpectralMatrix& input, std::size_t n,
                      std::array<double, kMaxDrones>& values, SpectralMatrix& vectors) noexcept {
    if (n < 1 || n > kMaxDrones) return false;
    SpectralMatrix a = input;
    vectors = {};
    values = {};
    for (std::size_t i=0; i<n; ++i) {
        vectors[i][i] = 1.;
        for (std::size_t j=0; j<n; ++j) {
            if (!std::isfinite(a[i][j]) || std::abs(a[i][j]) > 1e14 ||
                std::abs(a[i][j]-a[j][i]) > 1e-10) return false;
        }
    }
    bool converged = false;
    for (int sweep=0; sweep<100; ++sweep) {
        double max_off = 0.;
        for (std::size_t p=0; p<n; ++p) for (std::size_t q=p+1; q<n; ++q) {
            const double apq = a[p][q];
            max_off = std::max(max_off, std::abs(apq));
            if (std::abs(apq) <= 1e-12) continue;
            const double theta = (a[q][q]-a[p][p])/(2.*apq);
            const double t = std::copysign(1.,theta)/(std::abs(theta)+std::hypot(1.,theta));
            const double c = 1./std::sqrt(1.+t*t), s = t*c;
            a[p][p] -= t*apq; a[q][q] += t*apq; a[p][q] = a[q][p] = 0.;
            for (std::size_t r=0; r<n; ++r) {
                if (r != p && r != q) {
                    double arp=a[r][p], arq=a[r][q];
                    a[r][p]=a[p][r]=c*arp-s*arq;
                    a[r][q]=a[q][r]=s*arp+c*arq;
                }
                const double vrp=vectors[r][p], vrq=vectors[r][q];
                vectors[r][p]=c*vrp-s*vrq;
                vectors[r][q]=s*vrp+c*vrq;
            }
        }
        if (max_off <= 1e-10) { converged = true; break; }
    }
    if (!converged) return false;
    for (std::size_t i=0; i<n; ++i) values[i]=a[i][i];
    for (std::size_t i=0; i<n; ++i) for (std::size_t j=i+1; j<n; ++j) {
        if (values[j] > values[i]) {
            std::swap(values[i], values[j]);
            for (std::size_t k=0; k<n; ++k) std::swap(vectors[k][i], vectors[k][j]);
        }
    }
    return true;
}

SpectralFilter::SpectralFilter(std::size_t nodes, std::size_t window, const std::array<double, 3>& sigma,
                               double c_tw, double alpha, double local_max, double kappa) noexcept
    : n_(nodes), t_(window), sigma_(sigma), c_(c_tw), alpha_(alpha), local_max_(local_max), kappa_(kappa) {}

bool SpectralFilter::valid() const noexcept {
    if (n_ < 2 || n_ > kMaxDrones || t_ < 2 || t_ > kMaxWindow ||
        !std::isfinite(c_) || c_ < 0 || c_ > 20 || !std::isfinite(alpha_) || alpha_ <= 0 || alpha_ > 1 ||
        !std::isfinite(local_max_) || local_max_ < 1 || local_max_ > kMaxDrones ||
        !std::isfinite(kappa_) || kappa_ <= 0 || kappa_ > 100) return false;
    return std::all_of(sigma_.begin(), sigma_.end(), [](double s){ return std::isfinite(s) && s >= 1e-6 && s <= 1000.; });
}

void SpectralFilter::reset() noexcept { data_ = {}; cursor_ = filled_ = 0; anomaly_ = {}; }

int SpectralFilter::update(const double* v, std::size_t count, SpectralResult& out) noexcept {
    return update(v, count, out, nullptr);
}

int SpectralFilter::update(const double* v, std::size_t count, SpectralResult& out, SpectralModes* modes) noexcept {
    if (!valid() || !v || count != n_*3) return -1;
    for (std::size_t i=0; i<n_; ++i) for (std::size_t a=0; a<3; ++a)
        if (!std::isfinite(v[3*i+a]) || std::abs(v[3*i+a]/sigma_[a]) > 1e6) return -1;
    const auto old_cursor = cursor_, old_filled = filled_;
    std::array<std::array<double, kMaxDrones>, 3> old_column{};
    for (std::size_t a=0; a<3; ++a) old_column[a] = data_[a][cursor_];
    for (std::size_t i=0; i<n_; ++i) for (std::size_t a=0; a<3; ++a)
        data_[a][cursor_][i] = v[3*i+a]/sigma_[a];
    cursor_=(cursor_+1)%t_; filled_=std::min(t_, filled_+1);
    out = {}; out.samples = filled_;
    if (modes) *modes = {};
    if (filled_ < t_) return 0;
    const double sn=std::sqrt(static_cast<double>(n_)), st=std::sqrt(static_cast<double>(t_));
    const double crit=(st+sn)*(st+sn)/t_ + c_*(st+sn)*std::cbrt(1./st+1./sn)/t_;
    std::array<std::array<double, kMaxDrones>, 3> local{}, incoherent{};
    for (std::size_t axis=0; axis<3; ++axis) {
        SpectralMatrix mat{}, vectors{};
        std::array<double, kMaxDrones> values{};
        for (std::size_t i=0; i<n_; ++i) for (std::size_t j=i; j<n_; ++j) {
            double sum=0.;
            for (std::size_t k=0; k<t_; ++k) sum += data_[axis][k][i]*data_[axis][k][j];
            mat[i][j]=mat[j][i]=sum/static_cast<double>(t_);
        }
        if (!jacobi_symmetric(mat,n_,values,vectors)) {
            for (std::size_t a=0; a<3; ++a) data_[a][old_cursor] = old_column[a];
            cursor_ = old_cursor; filled_ = old_filled;
            return -1;
        }
        if (modes) for (std::size_t k=0;k<n_;++k) {
            modes->eigenvalues[axis][k]=values[k];
            for (std::size_t i=0;i<n_;++i) modes->modes[axis][k][i]=vectors[i][k];
        }
        out.largest[axis]=values[0]; out.critical[axis]=crit;
        for (std::size_t k=0; k<n_; ++k) {
            double ipr=0.;
            for (std::size_t i=0; i<n_; ++i) { double q=vectors[i][k]*vectors[i][k]; ipr+=q*q; }
            const double neff=ipr > 0 ? 1./ipr : 0.;
            if (k == 0) { out.ipr[axis]=ipr; out.effective[axis]=neff; }
            if (values[k] > crit && neff <= local_max_)
                for (std::size_t i=0; i<n_; ++i) local[axis][i] += vectors[i][k]*vectors[i][k];
        }
        if (values[0] <= crit || out.effective[axis] < alpha_*n_ || out.effective[axis] <= local_max_) continue;
        std::array<double,kMaxDrones> eigen{}, deviation{};
        for (std::size_t i=0; i<n_; ++i) eigen[i]=vectors[i][0];
        if (median(eigen,n_) < 0) for (std::size_t i=0; i<n_; ++i) eigen[i]=-eigen[i];
        const double med=median(eigen,n_);
        for (std::size_t i=0; i<n_; ++i) deviation[i]=std::abs(eigen[i]-med);
        const double tolerance=kappa_*std::max(median(deviation,n_), 1e-6);
        double norm=0.;
        for (std::size_t i=0; i<n_; ++i) {
            if (eigen[i] <= 0 || std::abs(eigen[i]-med) > tolerance) { incoherent[axis][i]=1.; eigen[i]=0.; }
            // Recurrent XY anomalies quarantine the contributor for all axes.
            // This is a heuristic, not proof of Byzantine behavior.
            if (anomaly_[i] >= 0.5) eigen[i]=0.;
            norm += eigen[i]*eigen[i];
        }
        if (norm <= 0.) continue;
        norm=std::sqrt(norm);
        double dot=0., l1=0.;
        for (std::size_t i=0; i<n_; ++i) {
            const double vi=eigen[i]/norm;
            dot += vi*data_[axis][(cursor_+t_-1)%t_][i]; l1 += std::abs(vi);
        }
        if (l1 > 0.) out.wind[axis]=sigma_[axis]*std::max(0.,1.-crit/values[0])*dot/l1;
    }
    for (std::size_t i=0; i<n_; ++i) {
        out.quarantined[i] = anomaly_[i] >= .5 ? 1. : 0.;
        const double xyanom=std::min(1.,local[0][i]+local[1][i]+incoherent[0][i]+incoherent[1][i]);
        anomaly_[i]=0.9*anomaly_[i]+0.1*xyanom;
        out.anomaly[i]=anomaly_[i];
        out.local_fault[i]=xyanom < 0.5 ? std::min(1.,local[2][i]) : 0.;
    }
    return 1;
}
}
