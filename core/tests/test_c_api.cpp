#include "hivemorph/c_api.h"
#include "hivemorph/self_model.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

void check(bool ok, const char* msg) { if (!ok) { std::cerr << msg << '\n'; std::exit(1); } }
int main() {
    check(hm_api_version() == 1, "version");
    check(hm_create(-1, 1) == nullptr, "invalid configuration");
    auto* handle = hm_create(0.1f, 1.0f);
    check(handle != nullptr, "create");
    hivemorph::OnlineSelfModel native(0.1f, 1.0f);
    hivemorph::TelemetrySample s{};
    s.dt_s = 0.01f;
    s.motor_cmd = {0.2f, 0.3f, 0.4f, 0.1f};
    float residual[4]{}, latent[8]{}, confidence{};
    for (int step = 0; step < 8; ++step) {
        s.angular_rate_rad_s[0] = step * 0.01f;
        s.linear_accel_m_s2[2] = step * 0.1f;
        auto r = native.update_checked(s);
        int status = hm_update(handle, s.angular_rate_rad_s.data(), 3, s.linear_accel_m_s2.data(), 3,
                               s.motor_cmd.data(), 4, s.dt_s, residual, 4);
        check(status == (step == 0 ? HM_INITIALIZED : HM_UPDATED), "status");
        for (int i=0; i<3; ++i) check(std::abs(residual[i]-r.residual.torque_residual[i]) < 1e-6f, "residual parity");
        check(std::abs(residual[3]-r.residual.thrust_residual) < 1e-6f, "thrust parity");
        check(hm_get_state(handle, latent, 8, &confidence) == 0, "state");
        for (int i=0; i<8; ++i) check(std::abs(latent[i]-native.latent()[i]) < 1e-6f, "state parity");
        check(std::abs(confidence-native.confidence()) < 1e-6f, "confidence parity");
    }
    check(hm_update(handle,s.angular_rate_rad_s.data(),2,s.linear_accel_m_s2.data(),3,
                    s.motor_cmd.data(),4,s.dt_s,residual,4) == HM_ERROR, "length validation");
    s.motor_cmd[0] = std::numeric_limits<float>::quiet_NaN();
    check(hm_update(handle,s.angular_rate_rad_s.data(),3,s.linear_accel_m_s2.data(),3,
                    s.motor_cmd.data(),4,s.dt_s,residual,4) == HM_INVALID_SAMPLE, "nan validation");
    check(hm_reset(handle) == 0, "reset");
    check(hm_get_state(handle,latent,8,&confidence) == 0 && latent[0] == 0 && confidence == 0.05f, "reset state");
    hm_destroy(handle);
    return 0;
}
