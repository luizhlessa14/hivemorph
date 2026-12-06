#ifndef HIVEMORPH_MIXER_RESIDUAL_HPP
#define HIVEMORPH_MIXER_RESIDUAL_HPP

#include "hivemorph/rbf_field.hpp"
#include <array>
#include <cstddef>

namespace hivemorph {
// Per-rotor observed operating point, not the true rotor efficiency. Acceleration
// is world-frame m/s^2 for nominal thrust at measured speed; torque is body N m.
struct RotorColumn {
    Vec3d acceleration_world{};
    Vec3d torque_body{};
};
struct MixerResidualResult {
    Vec3d environmental_acceleration{};
    Vec3d unexplained_torque{};
    double loss_fraction{};
    std::size_t rotor{};
    bool fault_suspected{};
    // False means the rotor hypothesis cannot explain measured torque reliably;
    // callers must not use that ambiguous sample as a trusted wind anchor.
    bool explained{};
};
// Single-rotor nonnegative loss hypothesis, same frame/units for each vector.
// This is a model-based decomposition, not a proof of actuator health. In
// particular, external torque and simultaneous failures are not identifiable.
// Returns false on invalid inputs and leaves out unchanged. Fixed storage only.
bool project_mixer_residual(const Vec3d& acceleration_residual_world,
                            const Vec3d& torque_residual_body,
                            const std::array<RotorColumn, 4>& columns,
                            MixerResidualResult& out) noexcept;
}
#endif
