#include "hivemorph/mixer_residual.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
using namespace hivemorph;
namespace {
bool near(double a, double b) { return std::abs(a-b)<1e-10; }
}
int main() {
    const std::array<RotorColumn,4> cols{{
        {{.3, -.2, 2.}, {.2,-.2,.08}},
        {{.3, -.2, 2.}, {.2,.2,-.08}},
        {{.3, -.2, 2.}, {-.2,.2,.08}},
        {{.3, -.2, 2.}, {-.2,-.2,-.08}}
    }};
    MixerResidualResult result{};
    const Vec3d wind{.7,-.4,.1};
    for (std::size_t rotor=0;rotor<4;++rotor) {
        Vec3d acc{}, tau{};
        for (std::size_t j=0;j<3;++j) {
            acc[j]=wind[j]-.4*cols[rotor].acceleration_world[j];
            tau[j]=-.4*cols[rotor].torque_body[j];
        }
        if (!project_mixer_residual(acc,tau,cols,result) || !result.explained ||
            !result.fault_suspected || result.rotor!=rotor || !near(result.loss_fraction,.4)) return 1;
        for (std::size_t j=0;j<3;++j)
            if (!near(result.environmental_acceleration[j],wind[j]) || !near(result.unexplained_torque[j],0)) return 2;
    }
    // Pure Z rotor deficit does not fabricate XY innovation.
    auto vertical=cols;
    for (auto& c:vertical) { c.acceleration_world[0]=0; c.acceleration_world[1]=0; }
    if (!project_mixer_residual({.7,-.4,-.7}, {-.08,.08,-.032},vertical,result) ||
        !near(result.environmental_acceleration[0],.7) || !near(result.environmental_acceleration[1],-.4)) return 3;
    // A measured torque outside all single-rotor spans must not be trusted.
    if (!project_mixer_residual(wind,{0.,0.,.3},cols,result) || result.explained) return 4;
    // Collinear duplicate columns cannot identify which rotor has failed.
    auto ambiguous=cols; ambiguous[1]=ambiguous[0];
    if (!project_mixer_residual(wind,{-.08,.08,-.032},ambiguous,result) || result.explained) return 6;
    result.loss_fraction=.123;
    if (project_mixer_residual({NAN,0,0},{0,0,0},cols,result) || result.loss_fraction!=.123) return 5;
    std::cout << "Mixer residual checks passed\n";
}
