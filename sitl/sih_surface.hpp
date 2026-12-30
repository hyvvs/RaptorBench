#pragma once
#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)
#error "Surface experiment is confined to the POSIX PX4 simulator"
#endif
#include <cstdlib>

namespace rb_sitl {
// Extra horizontal ground force in NED. The standard SIH fixed-wing body
// already has aerodynamic drag. Use bounded kinetic resistance, and cap
// at the force needed to reach rest in this step. No impulse on launch.
inline matrix::Vector3f resistance(float mass, float normal, float dt,
                                   const matrix::Vector3f &v)
{
    static const char *profile = std::getenv("RAPTOR_SIH_RESISTANCE");
    static const float mu = profile ? strtof(profile, nullptr) : 0.f;
    const float speed = sqrtf(v(0)*v(0)+v(1)*v(1));
    if (!(mu > 0.f && mu <= 0.6f && speed > 1.e-4f && normal > 0.f && dt > 0.f)) {
        return matrix::Vector3f(0.f, 0.f, 0.f);
    }
    const float k = -math::min(mass / dt, mu * normal / speed);
    return matrix::Vector3f(k * v(0), k * v(1), 0.f);
}
} // namespace rb_sitl
