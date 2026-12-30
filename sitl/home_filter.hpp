#pragma once
#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX) || !defined(CONFIG_MODULES_SIMULATION_SIMULATOR_SIH)
#error "This home altitude fixture requires the PX4 POSIX SIH build"
#endif
#include <cmath>
#include <cstdint>

namespace rb_sitl {
// Only the three inputs to the home drift comparison use this filter.
// No sensor, navigation estimate, or altitude setpoint is rewritten.
class HomeFilter {
public:
    explicit HomeFilter(float tau_s) : _tau_s(tau_s) {}

    bool update(uint64_t now, uint64_t gps_us, uint64_t baro_us, bool valid,
                float gps_m, float baro_m, float down_mps, uint64_t takeoff_us, float applied_m)
    {
        // SIH delivers GPS at 8 Hz and pressure at 20 Hz. Require distinct
        // samples within two baro intervals and never bridge a data gap.
        const uint64_t skew = gps_us > baro_us ? gps_us - baro_us : baro_us - gps_us;
        if (!valid || !std::isfinite(gps_m) || !std::isfinite(baro_m) || !std::isfinite(down_mps)
            || gps_us <= _gps_us || baro_us <= _baro_us || gps_us > now || baro_us > now
            || now - gps_us >= 1000000 || now - baro_us >= 1000000 || skew > 100000) {
            _start_us = 0;
            return false;
        }

        const uint64_t elapsed_us = gps_us - _gps_us;
        _gps_us = gps_us;
        _baro_us = baro_us;
        if (!_start_us || elapsed_us > 500000) {
            _start_us = gps_us;
            _takeoff_us = 0;
            _travel = 0.f;
            _gps = gps_m;
            _baro = baro_m;
            return false;
        }

        // Common vertical travel cancels in PX4's three pairwise differences.
        // Remove it before smoothing so a climb does not look like drift.
        const float dt_s = static_cast<float>(elapsed_us) * 1.e-6f;
        const float alpha = dt_s / (_tau_s + dt_s);
        _travel -= down_mps * dt_s;
        _gps += alpha * (gps_m - _travel - _gps);
        _baro += alpha * (baro_m - _travel - _baro);

        // Warm both filters on the ground. Re-anchor after a data gap
        // without undoing any correction PX4 has already published.
        if (!takeoff_us || gps_us < takeoff_us || gps_us - _start_us < 1000000) {
            return false;
        }
        if (_takeoff_us != takeoff_us) {
            _takeoff_us = takeoff_us;
            _baro0 = _baro;
            _gps0 = _gps + applied_m;
        }
        return true;
    }

    // All three heights share the same arbitrary vertical origin.
    float integrated() const { return _travel; }
    float baro() const { return _travel + (_baro - _baro0); }
    float gps() const { return _travel + (_gps - _gps0); }

private:
    const float _tau_s;
    uint64_t _gps_us{}, _baro_us{}, _start_us{}, _takeoff_us{};
    float _travel{}, _gps{}, _baro{}, _gps0{}, _baro0{};
};
} // namespace rb_sitl
