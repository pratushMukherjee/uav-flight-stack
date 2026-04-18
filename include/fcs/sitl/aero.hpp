// aero.hpp — very simple linear drag and ground-effect model.
#pragma once

#include "fcs/util/vec3.hpp"

namespace fcs {

struct AeroParams {
    double cd_linear{0.20};        // force per m/s in each body axis
    double ground_effect_h{0.5};   // meters; ground effect below this AGL
    double ground_effect_k{0.15};  // 0..1 fractional thrust boost at h=0
};

class Aero {
public:
    Aero() = default;
    explicit Aero(const AeroParams& p) : p_(p) {}

    void set_params(const AeroParams& p) { p_ = p; }
    const AeroParams& params() const { return p_; }

    // Linear drag force in body frame.
    Vec3 drag_force_body(const Vec3& vel_body) const {
        return Vec3{-p_.cd_linear * vel_body.x,
                    -p_.cd_linear * vel_body.y,
                    -p_.cd_linear * vel_body.z};
    }

    // Thrust multiplier (1 + k*(1 - h/H)) clamped when h < H.
    double ground_effect_multiplier(double altitude_m) const {
        if (altitude_m >= p_.ground_effect_h) return 1.0;
        if (altitude_m <= 0.0) return 1.0 + p_.ground_effect_k;
        const double t = 1.0 - (altitude_m / p_.ground_effect_h);
        return 1.0 + p_.ground_effect_k * t;
    }

private:
    AeroParams p_;
};

} // namespace fcs
