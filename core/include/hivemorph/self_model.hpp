#pragma once

#include <array>
#include <cstddef>

namespace hivemorph {

constexpr std::size_t kLatentDim = 8;
constexpr std::size_t kRotorCount = 4;

struct TelemetrySample {
    std::array<float, 3> angular_rate_rad_s{};
    std::array<float, 3> linear_accel_m_s2{};
    std::array<float, kRotorCount> motor_cmd{};
    float dt_s{0.004f};
};

struct DynamicsResidual {
    std::array<float, 3> torque_residual{};
    float thrust_residual{0.0f};
};

class OnlineSelfModel {
public:
    explicit OnlineSelfModel(float learning_rate = 0.05f, float decay = 0.995f) noexcept;

    // Updates internal morphology/dynamics latent state with zero heap allocations.
    DynamicsResidual update(const TelemetrySample& sample) noexcept;

    // Computes compensated rotor mixing commands from the current latent estimate.
    std::array<float, kRotorCount> compute_compensation(
        const std::array<float, kRotorCount>& nominal_cmd) const noexcept;

    const std::array<float, kLatentDim>& latent_state() const noexcept { return latent_; }
    float confidence() const noexcept { return confidence_; }

    void merge_hive_prior(const std::array<float, kLatentDim>& peer_latent, float weight) noexcept;

private:
    std::array<float, kLatentDim> latent_{};
    std::array<float, 3> prev_angular_rate_{};
    float learning_rate_;
    float decay_;
    float confidence_{0.0f};
    bool initialized_{false};
};

}  // namespace hivemorph
