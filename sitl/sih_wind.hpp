#pragma once
#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)
#error "This wind fixture requires PX4 SITL"
#endif
#include <cstdlib>
#include <cstring>

namespace rb_sitl {
// Horizontal air motion in the NED frame at simulation time t. The
// fixed-wing SIH ground model has no static friction. Use an explicit
// smooth surface layer, with zero flow at rest on the ground plane.
inline matrix::Vector3f wind(uint64_t t, float height_m)
{
    static const char *profile = std::getenv("RAPTOR_SIH_WIND");
    const float h = math::constrain(height_m * 0.5f, 0.f, 1.f);
    const float layer = h * h * (3.f - 2.f * h);
    float north = 0.f;
    float east = 0.f;
    if (profile != nullptr) {
        if (std::strcmp(profile, "head") == 0) {
            east = -1.5f;
        } else if (std::strcmp(profile, "tail") == 0) {
            east = 1.f;
        } else if (std::strcmp(profile, "cross") == 0) {
            north = 1.5f;
        } else if (std::strcmp(profile, "gust") == 0) {
            const float s = static_cast<float>(t) * 1.e-6f;
            north = 1.f + 0.8f * sinf(0.7f * s);
            east = -0.5f + 0.5f * sinf(0.37f * s);
        }
    }
    return matrix::Vector3f(layer * north, layer * east, 0.f);
}
} // namespace rb_sitl
