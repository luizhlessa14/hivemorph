#include "hivemorph/c_api.h"
#include "hivemorph/self_model.hpp"
#include <algorithm>
#include <cmath>
#include <new>

struct hm_model { hivemorph::OnlineSelfModel value; hm_model(float lr, float decay) : value(lr, decay) {} };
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
}
