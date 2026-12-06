#include "hivemorph/c_api.h"
#include "hivemorph/self_model.hpp"
#include "hivemorph/spectral_filter.hpp"
#include "hivemorph/rbf_field.hpp"
#include "hivemorph/spatial_diagnostics.hpp"
#include "hivemorph/spatial_rbf_filter.hpp"
#include "hivemorph/mixer_residual.hpp"
#include <algorithm>
#include <cmath>
#include <new>

struct hm_model { hivemorph::OnlineSelfModel value; hm_model(float lr, float decay) : value(lr, decay) {} };
struct hm_spectral {
    hivemorph::SpectralFilter value;
    size_t nodes;
    hm_spectral(size_t n, size_t t, const std::array<double,3>& sigma,
                double c, double alpha, double local, double kappa)
        : value(n, t, sigma, c, alpha, local, kappa), nodes(n) {}
};
struct hm_hybrid { hivemorph::SpatialRbfFilter value; size_t nodes;
    explicit hm_hybrid(const hivemorph::HybridConfig& c) : value(c), nodes(c.nodes) {} };
struct hm_rbf { hivemorph::RbfField value; explicit hm_rbf(hivemorph::RbfConfig cfg) : value(cfg) {} };
extern "C" {
int hm_api_version(void) { return 1; }
hm_model* hm_create(float lr, float decay) {
    if (!std::isfinite(lr) || !std::isfinite(decay) || lr < 0 || lr > 1 || decay < 0 || decay > 1) return nullptr;
    return new (std::nothrow) hm_model(lr, decay);
}
void hm_destroy(hm_model* model) { delete model; }
int hm_reset(hm_model* model) {
    if (!model) return HM_ERROR;
    model->value.reset();
    return 0;
}
int hm_update(hm_model* model, const float* gyro, size_t gyro_count,
              const float* accel, size_t accel_count, const float* motor, size_t motor_count,
              float dt, float* residual, size_t residual_count) {
    if (!model || !gyro || !accel || !motor || !residual || gyro_count != 3 || accel_count != 3 ||
        motor_count != 4 || residual_count != 4) return HM_ERROR;
    hivemorph::TelemetrySample sample{};
    std::copy_n(gyro, 3, sample.angular_rate_rad_s.begin());
    std::copy_n(accel, 3, sample.linear_accel_m_s2.begin());
    std::copy_n(motor, 4, sample.motor_cmd.begin());
    sample.dt_s = dt;
    const auto result = model->value.update_checked(sample);
    std::copy(result.residual.torque_residual.begin(), result.residual.torque_residual.end(), residual);
    residual[3] = result.residual.thrust_residual;
    switch (result.status) {
        case hivemorph::UpdateStatus::invalid_sample: return HM_INVALID_SAMPLE;
        case hivemorph::UpdateStatus::initialized: return HM_INITIALIZED;
        case hivemorph::UpdateStatus::updated: return HM_UPDATED;
    }
    return HM_ERROR;
}
int hm_get_state(const hm_model* model, float* latent, size_t count, float* confidence) {
    if (!model || !latent || !confidence || count != hivemorph::kLatentDim) return HM_ERROR;
    const auto& state = model->value.latent();
    std::copy(state.begin(), state.end(), latent);
    *confidence = model->value.confidence();
    return 0;
}

hm_spectral* hm_spectral_create(size_t n, size_t t, const double* sigma, size_t count,
                                double c, double alpha, double local, double kappa) {
    if (!sigma || count != 3) return nullptr;
    auto* model = new (std::nothrow) hm_spectral(n, t, {sigma[0],sigma[1],sigma[2]}, c, alpha, local, kappa);
    if (model && !model->value.valid()) { delete model; return nullptr; }
    return model;
}
void hm_spectral_destroy(hm_spectral* model) { delete model; }
int hm_spectral_reset(hm_spectral* model) {
    if (!model) return HM_ERROR;
    model->value.reset();
    return 0;
}
// Shared export keeps legacy output bytes and state semantics unchanged.
static void export_spectral(const hivemorph::SpectralResult& result, hm_spectral_result* output) {
    std::copy(result.wind.begin(),result.wind.end(),output->wind);
    std::copy(result.largest.begin(),result.largest.end(),output->largest);
    std::copy(result.critical.begin(),result.critical.end(),output->critical);
    std::copy(result.ipr.begin(),result.ipr.end(),output->ipr);
    std::copy(result.effective.begin(),result.effective.end(),output->effective);
    std::copy(result.local_fault.begin(),result.local_fault.end(),output->local_fault);
    std::copy(result.anomaly.begin(),result.anomaly.end(),output->anomaly);
    std::copy(result.quarantined.begin(),result.quarantined.end(),output->quarantined);
    output->samples=result.samples;
}
int hm_spectral_update(hm_spectral* model, const double* values, size_t count, hm_spectral_result* output) {
    if (!model || !values || !output) return HM_ERROR;
    hivemorph::SpectralResult result{};
    const int status=model->value.update(values, count, result);
    if (status < 0) return HM_INVALID_SAMPLE;
    export_spectral(result,output);
    return status;
}
int hm_spectral_update_modes(hm_spectral* model, const double* values, size_t count,
                             hm_spectral_result* output, double* eigenvalues, size_t ne,
                             double* modes, size_t nm) {
    if (!model || !values || !output || !eigenvalues || !modes ||
        ne!=3*model->nodes || nm!=3*model->nodes*model->nodes) return HM_ERROR;
    hivemorph::SpectralResult result{};
    hivemorph::SpectralModes eigensystem{};
    const int status=model->value.update(values,count,result,&eigensystem);
    if (status<0) return HM_INVALID_SAMPLE;
    export_spectral(result,output);
    const auto n=model->nodes;
    for (size_t a=0;a<3;++a) for (size_t k=0;k<n;++k) {
        eigenvalues[a*n+k]=eigensystem.eigenvalues[a][k];
        for (size_t i=0;i<n;++i) modes[(a*n+k)*n+i]=eigensystem.modes[a][k][i];
    }
    return status;
}

hm_rbf* hm_rbf_create(const double* sigma, size_t count, double ls, double lt, double sf,
                       double jitter, double age, double distance, double scale) {
    if (!sigma || count != 3) return nullptr;
    hivemorph::RbfConfig cfg{{sigma[0],sigma[1],sigma[2]},ls,lt,sf,jitter,age,distance,scale};
    auto* field = new (std::nothrow) hm_rbf(cfg);
    if (field && !field->value.valid()) { delete field; return nullptr; }
    return field;
}
void hm_rbf_destroy(hm_rbf* field) { delete field; }
int hm_rbf_reset(hm_rbf* field) {
    if (!field) return HM_ERROR;
    field->value.reset(); return 0;
}
int hm_rbf_add(hm_rbf* field, size_t owner, const double* p, size_t np, double t,
               const double* r, size_t nr, double gamma) {
    if (!field || !p || !r || np!=3 || nr!=3) return HM_ERROR;
    return field->value.add(owner,{p[0],p[1],p[2]},t,{r[0],r[1],r[2]},gamma) ? HM_UPDATED : HM_INVALID_SAMPLE;
}
int hm_rbf_predict(const hm_rbf* field, size_t owner, const double* p, size_t np, double t, hm_rbf_result* out) {
    if (!field || !p || !out || np!=3) return HM_ERROR;
    hivemorph::RbfPrediction result{};
    if (!field->value.predict(owner,{p[0],p[1],p[2]},t,result)) return HM_INVALID_SAMPLE;
    std::copy(result.mean.begin(), result.mean.end(), out->mean);
    std::copy(result.variance.begin(), result.variance.end(), out->variance);
    out->used=result.used; out->active=field->value.size(); return HM_UPDATED;
}

int hm_spatial_diagnostics(size_t n, const double* positions, size_t np, const double* mode, size_t nm,
                           const double* innovation, size_t ni, double length, double radius,
                           double min_degree, hm_spatial_result* out) {
    if (!positions || !mode || !innovation || !out || n<1 || n>HM_SPECTRAL_MAX_N ||
        np!=3*n || nm!=n || ni!=n) return HM_ERROR;
    std::array<hivemorph::Vec3d,HM_SPECTRAL_MAX_N> p{};
    for (size_t i=0;i<n;++i) for (size_t j=0;j<3;++j) p[i][j]=positions[3*i+j];
    hivemorph::SpatialResult r{};
    if (!hivemorph::spatial_diagnostics(n,p.data(),mode,innovation,length,radius,min_degree,r)) return HM_INVALID_SAMPLE;
    out->dirichlet=r.dirichlet;
    std::copy(r.degree.begin(),r.degree.end(),out->degree);
    std::copy(r.divergence.begin(),r.divergence.end(),out->divergence);
    std::copy(r.gamma.begin(),r.gamma.end(),out->gamma);
    return HM_UPDATED;
}

int hm_peel_spatial_mode(size_t n, const double* positions, size_t np, const double* mode, size_t nm,
                         const double* innovation, size_t ni, double length, double radius, double min_degree,
                         double max_energy, double min_divergence, double min_innovation, hm_peeling_result* out) {
    if (!positions || !mode || !innovation || !out || n<1 || n>HM_SPECTRAL_MAX_N ||
        np!=3*n || nm!=n || ni!=n) return HM_ERROR;
    std::array<hivemorph::Vec3d,HM_SPECTRAL_MAX_N> p{};
    for (size_t i=0;i<n;++i) for (size_t j=0;j<3;++j) p[i][j]=positions[3*i+j];
    std::array<bool,HM_SPECTRAL_MAX_N> empty{}; hivemorph::PeelingResult result{};
    if (!hivemorph::peel_spatial_mode(n,p.data(),mode,innovation,length,radius,min_degree,max_energy,
                                      min_divergence,min_innovation,empty,result)) return HM_INVALID_SAMPLE;
    *out={}; out->initial_energy=result.initial_energy; out->final_energy=result.final_energy;
    for (size_t i=0;i<n;++i) out->removed[i]=result.removed[i];
    return HM_UPDATED;
}

int hm_project_mixer_residual(const double* accel, size_t na, const double* torque, size_t nt,
                              const double* columns, size_t nc, hm_mixer_result* out) {
    if (!accel || !torque || !columns || !out || na!=3 || nt!=3 || nc!=24) return HM_ERROR;
    std::array<hivemorph::RotorColumn,4> c{};
    for (size_t i=0;i<4;++i) for (size_t a=0;a<3;++a) {
        c[i].acceleration_world[a]=columns[6*i+a]; c[i].torque_body[a]=columns[6*i+3+a];
    }
    hivemorph::MixerResidualResult result{};
    if (!hivemorph::project_mixer_residual({accel[0],accel[1],accel[2]},
                                            {torque[0],torque[1],torque[2]},c,result)) return HM_INVALID_SAMPLE;
    std::copy(result.environmental_acceleration.begin(),result.environmental_acceleration.end(),out->environmental_acceleration);
    std::copy(result.unexplained_torque.begin(),result.unexplained_torque.end(),out->unexplained_torque);
    out->loss_fraction=result.loss_fraction; out->rotor=result.rotor;
    out->fault_suspected=result.fault_suspected; out->explained=result.explained; return HM_UPDATED;
}
hm_hybrid* hm_hybrid_create(size_t n, size_t window, const double* sigma, size_t ns,
                            double length, double radius, double min_degree) {
    if (!sigma || ns!=3) return nullptr;
    hivemorph::HybridConfig c{}; c.nodes=n; c.window=window; c.sigma={sigma[0],sigma[1],sigma[2]};
    c.field.sigma=c.sigma; c.length=length; c.radius=radius; c.min_degree=min_degree;
    auto* filter=new (std::nothrow) hm_hybrid(c);
    if (filter && !filter->value.valid()) { delete filter; return nullptr; }
    return filter;
}
hm_hybrid* hm_hybrid_create_masked(size_t n, size_t window, const double* sigma, size_t ns,
                                   double length, double radius, double min_degree) {
    if (!sigma || ns!=3) return nullptr;
    hivemorph::HybridConfig c{}; c.nodes=n; c.window=window; c.sigma={sigma[0],sigma[1],sigma[2]};
    c.field.sigma=c.sigma; c.length=length; c.radius=radius; c.min_degree=min_degree; c.mask_fault_z=true; c.robust_divergence=true;
    auto* filter=new (std::nothrow) hm_hybrid(c);
    if (filter && !filter->value.valid()) { delete filter; return nullptr; }
    return filter;
}
int hm_hybrid_predict_masked(const hm_hybrid* f, size_t owner, const double* p, size_t np,
                             double t, hm_hybrid_prediction* out) {
    if (!f || !p || np!=3 || !out) return HM_ERROR;
    hivemorph::RbfPrediction result{};
    if (!f->value.predict(owner,{p[0],p[1],p[2]},t,result)) return HM_INVALID_SAMPLE;
    std::copy(result.mean.begin(),result.mean.end(),out->mean);
    std::copy(result.variance.begin(),result.variance.end(),out->variance);
    std::copy(result.used_axis.begin(),result.used_axis.end(),out->used_axis);
    out->active=f->value.size(); return HM_UPDATED;
}
int hm_hybrid_predict_v2(const hm_hybrid* f, size_t owner, const double* p, size_t np,
                         double t, hm_hybrid_prediction_v2* out) {
    if (!f || !p || np!=3 || !out) return HM_ERROR;
    hivemorph::RbfPrediction result{};
    if (!f->value.predict(owner,{p[0],p[1],p[2]},t,result)) return HM_INVALID_SAMPLE;
    std::copy(result.mean.begin(),result.mean.end(),out->mean);
    std::copy(result.variance.begin(),result.variance.end(),out->variance);
    std::copy(result.used_axis.begin(),result.used_axis.end(),out->used_axis);
    std::copy(result.recent_validated_axis.begin(),result.recent_validated_axis.end(),out->recent_validated_axis);
    out->active=f->value.size(); return HM_UPDATED;
}
int hm_hybrid_anchor(const hm_hybrid* f, size_t index, hm_hybrid_anchor_view* out) {
    if (!f || !out) return HM_ERROR;
    hivemorph::RbfAnchorView view{};
    if (!f->value.anchor(index,view)) return HM_INVALID_SAMPLE;
    *out={}; out->owner=view.owner; out->timestamp=view.timestamp; out->gamma=view.gamma;
    std::copy(view.position.begin(),view.position.end(),out->position);
    std::copy(view.residual.begin(),view.residual.end(),out->residual);
    for (size_t a=0;a<3;++a) out->valid_axis[a]=view.valid_axis[a];
    return HM_UPDATED;
}
void hm_hybrid_destroy(hm_hybrid* f) { delete f; }
int hm_hybrid_reset(hm_hybrid* f) { if (!f) return HM_ERROR; f->value.reset(); return 0; }
int hm_hybrid_update(hm_hybrid* f, const double* p, size_t np, const double* r, size_t nr,
                     const unsigned char* flags, size_t nf, double t, hm_hybrid_result* out) {
    if (!f || !p || !r || !flags || !out || np!=f->nodes*3 || nr!=f->nodes*3 || nf!=f->nodes) return HM_ERROR;
    std::array<hivemorph::Vec3d,HM_SPECTRAL_MAX_N> positions{}, residuals{};
    std::array<bool,HM_SPECTRAL_MAX_N> fault{};
    for (size_t i=0;i<f->nodes;++i) {
        if (flags[i]>1) return HM_INVALID_SAMPLE;
        fault[i]=flags[i]!=0;
        for (size_t a=0;a<3;++a) { positions[i][a]=p[3*i+a]; residuals[i][a]=r[3*i+a]; }
    }
    hivemorph::HybridResult result{};
    int status=f->value.update(positions.data(),residuals.data(),fault.data(),f->nodes,t,result);
    if (status<0) return HM_INVALID_SAMPLE;
    *out={}; out->samples=result.samples; out->anchors=result.anchors;
    for (size_t a=0;a<3;++a) {
        out->largest[a]=result.spectral.largest[a]; out->critical[a]=result.spectral.critical[a];
        out->ipr[a]=result.spectral.ipr[a]; out->effective[a]=result.spectral.effective[a];
        for (size_t k=0;k<f->nodes;++k) {
            out->eigenvalues[a*HM_SPECTRAL_MAX_N+k]=result.eigenvalues[a][k];
            out->dirichlet[a*HM_SPECTRAL_MAX_N+k]=result.dirichlet[a][k];
            out->regime[a*HM_SPECTRAL_MAX_N+k]=static_cast<unsigned char>(result.regime[a][k]);
        }
    }
    for (size_t i=0;i<f->nodes;++i) {
        out->degree[i]=result.degree[i]; out->gamma[i]=result.gamma[i];
        out->suspicious[i]=result.suspicious[i]; out->pending_scout[i]=result.pending_scout[i]; out->local_fault[i]=result.local_fault[i];
        for (size_t a=0;a<3;++a) {
            out->prediction[3*i+a]=result.prediction[i][a]; out->variance[3*i+a]=result.variance[i][a];
            out->innovation[3*i+a]=result.innovation[i][a]; out->divergence[3*i+a]=result.divergence[i][a];
        }
    }
    return status;
}
int hm_hybrid_predict(const hm_hybrid* f, size_t owner, const double* p, size_t np, double t, hm_rbf_result* out) {
    if (!f || !p || np!=3 || !out) return HM_ERROR;
    hivemorph::RbfPrediction result{};
    if (!f->value.predict(owner,{p[0],p[1],p[2]},t,result)) return HM_INVALID_SAMPLE;
    std::copy(result.mean.begin(),result.mean.end(),out->mean);
    std::copy(result.variance.begin(),result.variance.end(),out->variance);
    out->used=result.used; out->active=f->value.size();
    return HM_UPDATED;
}
}
