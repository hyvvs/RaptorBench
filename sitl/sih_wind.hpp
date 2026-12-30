#pragma once
#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)
#error "This wind fixture requires PX4 SITL"
#endif
#include <cstdlib>
#include <cstring>

namespace rb_sitl {
// Air motion in the NED frame at simulation time t. The
// fixed-wing SIH ground model has no static friction. Use an explicit
// smooth surface layer, with zero flow at rest on the ground plane.
inline matrix::Vector3f wind(uint64_t t, float height_m)
{
    static const char *profile = std::getenv("RAPTOR_SIH_WIND");
    const float h = math::constrain(height_m * 0.5f, 0.f, 1.f);
    const float layer = h * h * (3.f - 2.f * h);
    float north = 0.f;
    float east = 0.f;
    float down = 0.f;
    if (profile != nullptr) {
        if (std::strncmp(profile, "field-", 6) == 0) {
            static const unsigned seed = static_cast<unsigned>(std::strtoul(profile+6, nullptr, 10));
            const float s = static_cast<float>(t) * 1.e-6f;
            const float a = static_cast<float>(seed % 360U) * 0.01745329252f;
            const float u = 0.9f + 0.1f * static_cast<float>((seed / 7U) % 8U);
            const float shear = math::constrain((height_m-20.f)/12.f, -1.f, 1.f);
            const float phase = s*0.34f + a;
            float along = u;
            float side = 0.24f*sinf(phase*1.7f);
            switch (seed % 7U) {
            case 0: side = 0.f; break;
            case 1: along += 0.85f*tanhf(4.f*sinf(phase)); break;
            case 2:
                side += 0.38f*sinf(s*2.7f)+0.23f*sinf(s*4.3f+a);
                down = 0.22f*sinf(s*1.7f+a);
                break;
            case 3: down = -0.75f*math::max(0.f,sinf(phase)); break;
            case 4: down = 0.75f*math::max(0.f,sinf(phase)); break;
            case 5: along += 0.65f*shear; side += 0.35f*shear; break;
            default: along += 0.45f*sinf(phase); down = 0.32f*cosf(phase*1.4f); break;
            }
            north = along*cosf(a) - side*sinf(a);
            east = along*sinf(a) + side*cosf(a);
        } else if (std::strcmp(profile, "head") == 0) {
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
    return matrix::Vector3f(layer * north, layer * east, layer * down);
}
} // namespace rb_sitl
