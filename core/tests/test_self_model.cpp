#include "hivemorph/self_model.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace hivemorph;

void check(bool condition, const char* message) {
    if (!condition) { std::cerr << message << '\n'; std::exit(1); }
}

int main() {
    OnlineSelfModel model(0.1f, 1.0f);
    TelemetrySample sample{};
    sample.dt_s = 0.01f;
    sample.motor_cmd = {0.25f, 0.25f, 0.25f, 0.25f};
    check(model.update_checked(sample).status == UpdateStatus::initialized, "initialization status");
    sample.angular_rate_rad_s[0] = 0.01f;
    const auto residual = model.update(sample);
    check(std::abs(residual.torque_residual[0] - 1.0f) < 1e-5f, "angular residual");
    check(model.latent()[0] > 0.0f, "latent adapts");
    const auto before = model.latent();
    sample.dt_s = 0.0f;
    check(model.update_checked(sample).status == UpdateStatus::invalid_sample, "invalid status");
    check(model.latent() == before, "invalid sample changes state");
    sample.dt_s = 0.01f;
    sample.angular_rate_rad_s[0] = std::numeric_limits<float>::quiet_NaN();
    model.update(sample);
    check(model.latent() == before, "NaN sample changes state");
    sample.angular_rate_rad_s[0] = 10.0f;
    sample.linear_accel_m_s2[2] = 1000.0f;
    for (int i = 0; i < 100; ++i) model.update(sample);
    for (std::size_t i = 0; i < kLatentDim; ++i)
        check(std::abs(model.latent()[i]) <= (i < 4 ? 2.0f : 0.5f), "local latent bounds");
    const auto output = model.compute_compensation({1.0f, -1.0f, 0.5f, std::numeric_limits<float>::quiet_NaN()});
    for (float cmd : output) check(std::isfinite(cmd) && cmd >= 0.0f && cmd <= 1.0f, "command limits");
    model.reset();
    for (float value : model.latent()) check(value == 0.0f, "reset latent");
    check(model.confidence() == 0.05f, "reset confidence");
    sample.angular_rate_rad_s[0] = 0.0f;
    check(model.update_checked(sample).status == UpdateStatus::initialized, "reset history");
    check(model.update_checked(sample).status == UpdateStatus::updated, "update status");
    return 0;
}
