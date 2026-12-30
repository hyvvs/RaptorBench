"""Check the arm transition, optionally against a prepared PX4 simulator build.

Set RAPTOR_TIMER_TEST_ROOT to the prepared PX4 root to also run a native
regression of the POSIX timer dispatch order. This does not start PX4.
"""
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest

import stable_timer


GYRO=Path('src/modules/gyro_calibration/GyroCalibration.cpp')


class TimerInstaller(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.source=self.root/GYRO
        self.source.parent.mkdir(parents=True)
        self.original=('if (armed != _armed) {\n'+stable_timer._SWITCH+'\n\n'
                       '\t\t\t\t_armed = armed;\n\t\t\t\tReset();\n\t\t\t\treturn;\n'
                       '}\nif (_armed) {\n\t\t// do nothing if armed\n\t\treturn;\n}')
        self.source.write_text(self.original)

    def test_only_interval_switch_is_guarded_and_repeatable(self):
        stable_timer.install(self.root)
        stable_timer.install(self.root)
        source=self.source.read_text()
        self.assertIn('#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)',source)
        self.assertEqual(source.replace(stable_timer._GUARDED,stable_timer._SWITCH),self.original)

    def test_unrecognized_arm_logic_stops_before_writing(self):
        for text in ('Reset();','do nothing if armed','ScheduleOnInterval(10_s);'):
            changed=self.original.replace(text,'')
            self.source.write_text(changed)
            with self.assertRaises(ValueError):
                stable_timer.install(self.root)
            self.assertEqual(self.source.read_text(),changed)


def _timer_source(root):
    # Use the local PX4 source for the dispatch and queue behavior. The
    # fixture supplies a clock and a single deterministic interleaving.
    hrt=(root/'platforms/posix/src/px4/common/drv_hrt.cpp').read_text()
    hdr=(root/'src/drivers/drv_hrt.h').read_text()
    gyro=(root/GYRO).read_text()
    if stable_timer._GUARDED not in gyro:
        raise ValueError('Run sitl/prepare.py before the timer test')
    change=gyro[gyro.index('if (armed != _armed) {'):gyro.index('if (_system_calibrating !=')]
    change+=gyro[gyro.index('if (_armed) {'):gyro.index('if (_system_calibrating) {')]
    src='#include <stdint.h>\n#include <cstdio>\n#include <queue.h>\n'
    src+=hdr[hdr.index('typedef uint64_t'):hdr.index('} *hrt_call_t;')+len('} *hrt_call_t;')]
    src+="""
#define PX4_DEBUG(...)
static hrt_abstime epoch;
static sq_queue_t callout_queue{};
static hrt_abstime hrt_absolute_time() { return epoch; }
// The clock driver calls the dispatcher every 5 ms, single threaded.
static void hrt_call_reschedule() {}
static void hrt_lock() {}
static void hrt_unlock() {}
"""
    for name in ['hrt_call_enter','hrt_call_internal','hrt_call_every','hrt_call_invoke']:
        start=name+'(struct hrt_call *entry' if name!='hrt_call_invoke' else 'hrt_call_invoke()\n{'
        i=hrt.index(start)
        src+='\nstatic void '+hrt[i:hrt.index('\n}',i)+2]
    src+="""
static hrt_call gyro, sensor;
static int samples, resets, calibrations;
static bool _armed;
static constexpr hrt_abstime INTERVAL_US=20000;
static constexpr hrt_abstime operator"" _s(unsigned long long seconds) { return seconds*1000000; }
static void tick(void *) { ++samples; }
static void run(void *);
static void ScheduleOnInterval(hrt_abstime interval) {
    hrt_call_every(&gyro, 0, interval, &run, nullptr);
}
static void Reset() { ++resets; }
static void run(void *) {
    // The gyro worker sees arming and completes before the dispatcher
    // gets the timer lock back. Use the actual PX4 transition below.
    const bool armed = true;
"""+change+"""
    ++calibrations;
}
int main() {
    epoch=100000;
    ScheduleOnInterval(INTERVAL_US);
    hrt_call_every(&sensor, 50000, 50000, &tick, nullptr);
    for (;epoch<=2100000; epoch+=5000) hrt_call_invoke();
    printf("%d %d %d",samples,resets,calibrations);
}
"""
    return src


@unittest.skipUnless(os.environ.get('RAPTOR_TIMER_TEST_ROOT'),'Optional PX4 POSIX timer regression')
class Native(unittest.TestCase):
    def test_arm_transition_during_dispatch(self):
        root=Path(os.environ['RAPTOR_TIMER_TEST_ROOT']).resolve()
        queue=root/'build/px4_sitl_default/platforms/common/work_queue/libwork_queue.a'
        with TemporaryDirectory() as temp:
            path=Path(temp)/'timer.cpp'
            path.write_text(_timer_source(root))
            binary=path.with_suffix('')
            for flags,expected in [([],b'0 1 0'),(['-DCONFIG_ARCH_BOARD_PX4_SITL','-D__PX4_POSIX'],b'40 1 0')]:
                subprocess.run(['g++','-std=c++17','-I'+str(root/'platforms/posix/include'),*flags,
                                str(path),str(queue),'-o',str(binary)],check=True,timeout=30.)
                self.assertEqual(subprocess.check_output([str(binary)],timeout=3.),expected)
