#pragma once

#include <array>
#include <cstddef>

namespace hivemorph {

inline constexpr std::size_t kRotorCount = 4;
inline constexpr std::size_t kLatentDim = 8;

// Prototype signals; motor commands are normalized to [0, 1].
struct TelemetrySample {
    std::array<float, 3> angular_rate_rad_s{};
    std::array<float, 3> linear_accel_m_s2{};
    std::array<float, kRotorCount> motor_cmd{};
    float dt_s{};
};

struct DynamicsResidual {
    std::array<float, 3> torque_residual{};
    float thrust_residual{};
};

class OnlineSelfModel {
public:
    explicit OnlineSelfModel(float learning_rate = 0.02f, float decay = 0.99f) noexcept;
    DynamicsResidual update(const TelemetrySample& sample) noexcept;
    std::array<float, kRotorCount> compute_compensation(
        const std::array<float, kRotorCount>& nominal_cmd) const noexcept;
    void merge_hive_prior(const std::array<float, kLatentDim>& peer_latent, float weight) noexcept;
    const std::array<float, kLatentDim>& latent() const noexcept { return latent_; }
    float confidence() const noexcept { return confidence_; }

private:
    float learning_rate_;
    float decay_;
    bool initialized_{false};
    std::array<float, 3> prev_angular_rate_{};
    std::array<float, kLatentDim> latent_{};
    float confidence_{0.05f};
};

}  // namespace hivemorph
