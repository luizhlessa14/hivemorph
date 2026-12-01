#include "hivemorph/self_model.hpp"

#include <algorithm>
#include <cmath>

namespace hivemorph {

namespace {
constexpr float kGravity = 9.80665f;
constexpr float kMaxLatentMag = 2.0f;
}  // namespace

OnlineSelfModel::OnlineSelfModel(float learning_rate, float decay) noexcept
    : learning_rate_(learning_rate), decay_(decay) {}

DynamicsResidual OnlineSelfModel::update(const TelemetrySample& sample) noexcept {
    DynamicsResidual residual{};
    if (!initialized_ || sample.dt_s <= 0.0f) {
        prev_angular_rate_ = sample.angular_rate_rad_s;
        initialized_ = true;
        return residual;
    }

    const float cmd_roll = (sample.motor_cmd[1] + sample.motor_cmd[2]) -
                           (sample.motor_cmd[0] + sample.motor_cmd[3]);
    const float cmd_pitch = (sample.motor_cmd[0] + sample.motor_cmd[1]) -
                            (sample.motor_cmd[2] + sample.motor_cmd[3]);
    const float cmd_yaw = (sample.motor_cmd[0] + sample.motor_cmd[2]) -
                          (sample.motor_cmd[1] + sample.motor_cmd[3]);

    const std::array<float, 3> expected_alpha{cmd_roll, cmd_pitch, cmd_yaw};
    float error_norm = 0.0f;

    for (std::size_t i = 0; i < 3; ++i) {
        const float observed_alpha =
            (sample.angular_rate_rad_s[i] - prev_angular_rate_[i]) / sample.dt_s;
        residual.torque_residual[i] = observed_alpha - (expected_alpha[i] + latent_[i]);
        latent_[i] = std::clamp(
            decay_ * latent_[i] + learning_rate_ * residual.torque_residual[i],
            -kMaxLatentMag,
            kMaxLatentMag);
        error_norm += residual.torque_residual[i] * residual.torque_residual[i];
    }

    float total_cmd = 0.0f;
    for (float cmd : sample.motor_cmd) {
        total_cmd += cmd;
    }
    const float expected_az = total_cmd * kGravity - kGravity;
    residual.thrust_residual = sample.linear_accel_m_s2[2] - (expected_az + latent_[3]);
    latent_[3] = std::clamp(
        decay_ * latent_[3] + learning_rate_ * residual.thrust_residual,
        -kMaxLatentMag,
        kMaxLatentMag);

    for (std::size_t r = 0; r < kRotorCount; ++r) {
        const float health_grad = residual.thrust_residual * sample.motor_cmd[r] * 0.25f;
        latent_[4 + r] = std::clamp(
            decay_ * latent_[4 + r] + learning_rate_ * health_grad,
            -0.5f,
            0.5f);
    }

    prev_angular_rate_ = sample.angular_rate_rad_s;
    confidence_ = std::clamp(1.0f / (1.0f + std::sqrt(error_norm)), 0.05f, 1.0f);
    return residual;
}

std::array<float, kRotorCount> OnlineSelfModel::compute_compensation(
    const std::array<float, kRotorCount>& nominal_cmd) const noexcept {
    std::array<float, kRotorCount> adjusted{};
    for (std::size_t r = 0; r < kRotorCount; ++r) {
        const float scale = 1.0f - latent_[4 + r];
        adjusted[r] = std::clamp(nominal_cmd[r] * scale, 0.0f, 1.0f);
    }
    return adjusted;
}

void OnlineSelfModel::merge_hive_prior(
    const std::array<float, kLatentDim>& peer_latent,
    float weight) noexcept {
    const float alpha = std::clamp(weight, 0.0f, 0.5f);
    for (std::size_t i = 0; i < kLatentDim; ++i) {
        latent_[i] = (1.0f - alpha) * latent_[i] + alpha * peer_latent[i];
    }
}

}  // namespace hivemorph
