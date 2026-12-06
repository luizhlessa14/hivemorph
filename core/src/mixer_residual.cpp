#include "hivemorph/mixer_residual.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace hivemorph {
namespace {
bool valid(const Vec3d& v) noexcept {
    for (double x : v) if (!std::isfinite(x) || std::abs(x) > 1000.) return false;
    return true;
}
double dot3(const Vec3d& a, const Vec3d& b) noexcept {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
}
bool project_mixer_residual(const Vec3d& accel, const Vec3d& torque,
                            const std::array<RotorColumn,4>& columns,
                            MixerResidualResult& out) noexcept {
    if (!valid(accel) || !valid(torque)) return false;
    for (const auto& c : columns)
        if (!valid(c.acceleration_world) || !valid(c.torque_body)) return false;
    MixerResidualResult result{};
    result.environmental_acceleration=accel;
    result.unexplained_torque=torque;
    const double norm=dot3(torque,torque);
    // A small measured torque supports no rotor hypothesis; it does not
    // prove that an undetectable fault is absent.
    if (norm <= 1e-6) { result.explained=true; out=result; return true; }
    double best=std::numeric_limits<double>::infinity();
    double second=std::numeric_limits<double>::infinity(), loss=0.;
    std::size_t rotor=0;
    for (std::size_t i=0;i<columns.size();++i) {
        const Vec3d& c=columns[i].torque_body;
        const double cnorm=dot3(c,c);
        if (cnorm<=1e-8) continue;
        const double candidate=std::clamp(-dot3(torque,c)/cnorm, 0., 1.);
        double error=0.;
        for (std::size_t j=0;j<3;++j) {
            const double e=torque[j]+candidate*c[j];
            error+=e*e;
        }
        if (error < best) { second=best; best=error; loss=candidate; rotor=i; }
        else if (error < second) second=error;
    }
    if (loss >= .08 && best < .35*norm && second-best > .01*norm) {
        result.explained=true; result.fault_suspected=true;
        result.loss_fraction=loss; result.rotor=rotor;
        for (std::size_t j=0;j<3;++j) {
            // Residual contains negative thrust due to loss: remove that
            // hypothesis, not the vehicle-specific torque, from wind input.
            result.environmental_acceleration[j] += loss*columns[rotor].acceleration_world[j];
            result.unexplained_torque[j] += loss*columns[rotor].torque_body[j];
        }
    }
    out=result;
    return true;
}
}
