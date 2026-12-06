#include "hivemorph/c_api.h"
#include "hivemorph/self_model.hpp"
#include "hivemorph/spectral_filter.hpp"
#include <algorithm>
#include <cmath>
#include <new>

struct hm_model { hivemorph::OnlineSelfModel value; hm_model(float lr, float decay) : value(lr, decay) {} };
struct hm_spectral {
    hivemorph::SpectralFilter value;
    hm_spectral(size_t n, size_t t, const std::array<double,3>& sigma,
                double c, double alpha, double local, double kappa)
        : value(n, t, sigma, c, alpha, local, kappa) {}
};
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
int hm_spectral_update(hm_spectral* model, const double* values, size_t count, hm_spectral_result* output) {
    if (!model || !values || !output) return HM_ERROR;
    hivemorph::SpectralResult result{};
    const int status=model->value.update(values, count, result);
    if (status < 0) return HM_INVALID_SAMPLE;
    std::copy(result.wind.begin(),result.wind.end(),output->wind);
    std::copy(result.largest.begin(),result.largest.end(),output->largest);
    std::copy(result.critical.begin(),result.critical.end(),output->critical);
    std::copy(result.ipr.begin(),result.ipr.end(),output->ipr);
    std::copy(result.effective.begin(),result.effective.end(),output->effective);
    std::copy(result.local_fault.begin(),result.local_fault.end(),output->local_fault);
    std::copy(result.anomaly.begin(),result.anomaly.end(),output->anomaly);
    std::copy(result.quarantined.begin(),result.quarantined.end(),output->quarantined);
    output->samples=result.samples;
    return status;
}
}
