#include "hivemorph/self_model.hpp"

#include <algorithm>
#include <cmath>

namespace hivemorph {
namespace {
constexpr float kGravity = 9.80665f;
constexpr float kMaxLatentMag = 2.0f;
constexpr float kMinDt = 1e-4f;
constexpr float kMaxDt = 1.0f;

template <std::size_t N>
bool all_finite(const std::array<float, N>& values) noexcept {
    return std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); });
}
}  // namespace

OnlineSelfModel::OnlineSelfModel(float learning_rate, float decay) noexcept
    : learning_rate_(std::isfinite(learning_rate) ? std::clamp(learning_rate, 0.0f, 1.0f) : 0.02f),
      decay_(std::isfinite(decay) ? std::clamp(decay, 0.0f, 1.0f) : 0.99f) {}

UpdateResult OnlineSelfModel::update_checked(const TelemetrySample& sample) noexcept {
    DynamicsResidual residual{};
    // Reject the entire sample without changing history or model state.
    if (!std::isfinite(sample.dt_s) || sample.dt_s < kMinDt || sample.dt_s > kMaxDt ||
        !all_finite(sample.angular_rate_rad_s) || !all_finite(sample.linear_accel_m_s2) ||
        !all_finite(sample.motor_cmd) ||
        !std::all_of(sample.motor_cmd.begin(), sample.motor_cmd.end(),
                     [](float cmd) { return cmd >= 0.0f && cmd <= 1.0f; })) {
        return {UpdateStatus::invalid_sample, residual};
    }
    if (!initialized_) {
        prev_angular_rate_ = sample.angular_rate_rad_s;
        initialized_ = true;
        return {UpdateStatus::initialized, residual};
    }

    const float cmd_roll = (sample.motor_cmd[1] + sample.motor_cmd[2]) -
                           (sample.motor_cmd[0] + sample.motor_cmd[3]);
    const float cmd_pitch = (sample.motor_cmd[0] + sample.motor_cmd[1]) -
                            (sample.motor_cmd[2] + sample.motor_cmd[3]);
    const float cmd_yaw = (sample.motor_cmd[0] + sample.motor_cmd[2]) -
                          (sample.motor_cmd[1] + sample.motor_cmd[3]);
    const std::array<float, 3> expected_alpha{cmd_roll, cmd_pitch, cmd_yaw};

    // Calculate in double to prevent finite float inputs from overflowing intermediate
    // arithmetic. Bound residuals before storing them or using them in updates.
    constexpr double kMaxResidual = 1000.0;
    double error_norm = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
        const double observed_alpha = (static_cast<double>(sample.angular_rate_rad_s[i]) -
                                       prev_angular_rate_[i]) / sample.dt_s;
        const double error = std::clamp(observed_alpha - expected_alpha[i] - latent_[i],
                                        -kMaxResidual, kMaxResidual);
        residual.torque_residual[i] = static_cast<float>(error);
        latent_[i] = std::clamp(decay_ * latent_[i] + learning_rate_ * residual.torque_residual[i],
                                -kMaxLatentMag, kMaxLatentMag);
        error_norm += error * error;
    }

    float total_cmd = 0.0f;
    for (float cmd : sample.motor_cmd) total_cmd += cmd;
    const float expected_az = total_cmd * kGravity - kGravity;
    residual.thrust_residual = static_cast<float>(std::clamp(
        static_cast<double>(sample.linear_accel_m_s2[2]) - expected_az - latent_[3],
        -kMaxResidual, kMaxResidual));
    latent_[3] = std::clamp(decay_ * latent_[3] + learning_rate_ * residual.thrust_residual,
                            -kMaxLatentMag, kMaxLatentMag);
    for (std::size_t r = 0; r < kRotorCount; ++r) {
        const float health_grad = residual.thrust_residual * sample.motor_cmd[r] * 0.25f;
        latent_[4 + r] = std::clamp(decay_ * latent_[4 + r] + learning_rate_ * health_grad,
                                    -0.5f, 0.5f);
    }
    prev_angular_rate_ = sample.angular_rate_rad_s;
    error_norm += static_cast<double>(residual.thrust_residual) * residual.thrust_residual;
    confidence_ = static_cast<float>(std::clamp(1.0 / (1.0 + std::sqrt(error_norm)), 0.05, 1.0));
    return {UpdateStatus::updated, residual};
}

DynamicsResidual OnlineSelfModel::update(const TelemetrySample& sample) noexcept {
    return update_checked(sample).residual;
}

void OnlineSelfModel::reset() noexcept {
    initialized_ = false;
    prev_angular_rate_.fill(0.0f);
    latent_.fill(0.0f);
    confidence_ = 0.05f;
}

std::array<float, kRotorCount> OnlineSelfModel::compute_compensation(
    const std::array<float, kRotorCount>& nominal_cmd) const noexcept {
    std::array<float, kRotorCount> adjusted{};
    for (std::size_t r = 0; r < kRotorCount; ++r) {
        const float cmd = std::isfinite(nominal_cmd[r]) ? nominal_cmd[r] : 0.0f;
        adjusted[r] = std::clamp(cmd * (1.0f - latent_[4 + r]), 0.0f, 1.0f);
    }
    return adjusted;
}

void OnlineSelfModel::merge_hive_prior(
    const std::array<float, kLatentDim>& peer_latent, float weight) noexcept {
    if (!std::isfinite(weight) || !all_finite(peer_latent)) return;
    const float alpha = std::clamp(weight, 0.0f, 0.5f);
    for (std::size_t i = 0; i < kLatentDim; ++i) {
        const float limit = i < 4 ? kMaxLatentMag : 0.5f;
        const double merged = (1.0 - alpha) * latent_[i] + alpha * static_cast<double>(peer_latent[i]);
        latent_[i] = static_cast<float>(std::clamp(merged, -static_cast<double>(limit),
                                                    static_cast<double>(limit)));
    }
}
}  // namespace hivemorph
