"""Native home drift tests. No PX4 process or aircraft link is opened.

Set RAPTOR_HOME_TEST_ROOT to a v1.17.0 PX4 checkout to test installation
on a temporary copy of the exact Commander sources as well.
"""
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import home_filter
else:
    import home_filter


_NATIVE = r"""
#include "home_filter.hpp"
#include <cassert>
#include <cstdio>

int main()
{
    constexpr uint64_t start = 1000000, takeoff = 11000000, step = 15000000;
    rb_sitl::HomeFilter filter(5.f);
    float offset = 0.f, max_baro_err = 0.f;
    unsigned corrections = 0, first_delay_ms = 0;
    for (uint64_t t = start; t <= step + 20000000; t += 125000) {
        const bool flying = t >= takeoff;
        const float h = flying ? 5.f * (t - takeoff) * 1.e-6f : 0.f;
        const float bias = t == takeoff ? 2.f : (t >= step ? 4.f : 0.f);
        // Unknown static baro bias, takeoff GPS spike, sustained GPS
        // change after four seconds. GPS climbs at 5 m/s throughout.
        const bool paired = filter.update(t, t, t - 25000, true, 488.f + h + bias,
                                          503.f + h, t > takeoff ? -5.f : 0.f,
                                          flying ? takeoff : 0, offset);
        assert(paired == flying);
        if (!paired) continue;
        const float b = filter.baro(), v = filter.integrated(), g = filter.gps() + offset;
        max_baro_err = fmaxf(max_baro_err, fabsf(b - h));
        // Same consistency comparison and strict 1 m threshold as PX4.
        if (fabsf(b - v) < fabsf(b - g) && fabsf(b - v) < fabsf(v - g) && fabsf(b - g) > 1.f) {
            assert(t >= step);
            if (!corrections++) first_delay_ms = (t - step) / 1000;
            offset += b - g;
        }
    }
    printf("%f %u %u %f\n", max_baro_err, corrections, first_delay_ms, offset);

    // Reject duplicate, reordered, future, stale, unpaired and invalid
    // inputs, then require fresh history before re-anchoring.
    const uint64_t last = step + 20000000, next = last + 125000;
    auto check = [&](uint64_t now, uint64_t gps, uint64_t baro, bool valid,
                     float gps_m, float baro_m, float down) {
        auto copy = filter;
        assert(!copy.update(now, gps, baro, valid, gps_m, baro_m, down, takeoff, offset));
        for (int i = 0; i <= 8; ++i) {
            const uint64_t t = now + (i + 1) * 125000;
            const bool paired = copy.update(t, t, t, true, 612.f, 623.f, 0.f, takeoff, offset);
            assert(paired == (i == 8));
        }
        assert(fabsf(copy.baro() - copy.gps() - offset) < 0.001f);
    };
    check(next, last, next, true, 612, 623, 0);
    check(next, last - 1, next, true, 612, 623, 0);
    check(next, next, last - 25000, true, 612, 623, 0);
    check(next, next + 1, next, true, 612, 623, 0);
    check(next, next, next + 1, true, 612, 623, 0);
    check(next + 1000000, next, next, true, 612, 623, 0);
    check(next, next, next - 100001, true, 612, 623, 0);
    check(next, next, next, false, 612, 623, 0);
    check(next, next, next, true, NAN, 623, 0);
    check(next, next, next, true, 612, NAN, 0);
    check(next, next, next, true, 612, 623, NAN);
    const uint64_t gap = next + 500000;
    assert(!filter.update(gap, gap, gap, true, 612, 623, 0, takeoff, offset));
}
"""


@unittest.skipUnless(shutil.which('c++'), 'Requires a C++14 compiler')
class Native(unittest.TestCase):
    def test_climb_spike_step_and_bad_pairs(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / 'home.cpp'
            path.write_text(_NATIVE)
            exe = path.with_suffix('')
            subprocess.run(['c++', '-std=c++14', '-Wall', '-Wextra', '-Werror',
                            '-DCONFIG_ARCH_BOARD_PX4_SITL', '-D__PX4_POSIX',
                            '-DCONFIG_MODULES_SIMULATION_SIMULATOR_SIH',
                            '-I' + str(Path(__file__).parent), str(path), '-o', str(exe)],
                           check=True, timeout=30)
            error, count, delay, offset = subprocess.check_output(
                [str(exe)], text=True, timeout=5).split()
            self.assertLess(float(error), .05)
            self.assertGreater(int(count), 0)
            self.assertTrue(1000 <= int(delay) <= 2000)
            self.assertLessEqual(abs(float(offset) + 4.), 1.)


class Installer(unittest.TestCase):
    def test_unknown_revision_is_untouched(self):
        with TemporaryDirectory() as temp:
            folder = Path(temp) / 'src/modules/commander'
            folder.mkdir(parents=True)
            source = folder / 'HomePosition.hpp'
            source.write_text('unknown version')
            with self.assertRaises(ValueError):
                home_filter.install(Path(temp))
            self.assertEqual(list(folder.iterdir()), [source])
            self.assertEqual(source.read_text(), 'unknown version')

    @unittest.skipUnless(os.environ.get('RAPTOR_HOME_TEST_ROOT'), 'Optional PX4 source copy')
    def test_install_preserves_px4_correction_and_rejects_later_edits(self):
        with TemporaryDirectory() as temp:
            rel = Path('src/modules/commander')
            src = Path(os.environ['RAPTOR_HOME_TEST_ROOT']) / rel
            dest = Path(temp) / rel
            dest.mkdir(parents=True)
            for name in ('HomePosition.cpp', 'HomePosition.hpp'):
                backup = src / (name + '.rb-orig')
                shutil.copyfile(backup if backup.exists() else src / name, dest / name)
            source = dest / 'HomePosition.cpp'
            original = source.read_text()
            home_filter.install(Path(temp))
            patched = source.read_text()
            self.assertIn('PX4_INFO("RB_SIH_HOME_FILTER")', patched)
            self.assertIn('if (paired && _param_com_home_en.get() && _gps_position_for_home_valid', patched)
            self.assertEqual(patched.count('now < _takeoff_time + kHomePositionCorrectionTimeWindow'), 2)
            self.assertTrue(patched.endswith(original[original.index('const float gps_alt_with_home_offset'):]))
            home_filter.install(Path(temp))
            self.assertEqual(source.read_text(), patched)
            source.write_text(patched.replace('kAltitudeDifferenceThreshold', '0.f'))
            with self.assertRaises(ValueError):
                home_filter.install(Path(temp))
