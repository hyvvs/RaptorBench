"""Compile the pinned heading wrapper and the patched sector expression."""
from pathlib import Path
import os
import subprocess
from tempfile import TemporaryDirectory
import unittest


def snippet(source,start,end):
    begin=source.index(start)
    return source[begin:source.index(end,begin)]


@unittest.skipUnless(os.environ.get('RAPTOR_HOME_TEST_ROOT'),'Optional PX4 native sector check')
class AirspeedSector(unittest.TestCase):
    def test_rounding_at_end_of_turn(self):
        src=Path(os.environ['RAPTOR_HOME_TEST_ROOT'])/'src'
        helper=(src/'lib/matrix/matrix/helper_functions.hpp').read_text()
        validator=(src/'modules/airspeed_selector/AirspeedValidator.cpp').read_text()
        # Exercise the actual float implementation plus the guarded expression
        # installed in PX4, without needing a running ROS 2 node or simulator.
        code="""#include <cassert>
#include <cmath>
#include <limits>
#define PX4_ISFINITE std::isfinite
#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f
#endif
namespace matrix {
namespace detail {
"""
        code+=snippet(helper,'template<typename Floating>','} // namespace detail')+'}\n'
        code+=snippet(helper,'inline float wrap(', '/**')
        code+=snippet(helper,'template<typename Type>\nType wrap_2pi(', '/**')+'}\n'
        code+="""
constexpr int SCALE_CHECK_SAMPLES = 12;
int selected = -1;
void record(float course_over_ground_rad) {
"""
        body=snippet(validator,'// A tiny negative angle','_scale_check_groundspeed(segment_index)')
        code+=body+"""
    selected=segment_index;
}
int main() {
    // At this magnitude the original float computation rounds to 2*pi.
    const float near_zero=matrix::wrap_2pi(atan2f(-1.e-7f,10.f));
    assert(int(12*near_zero/(2.f*M_PI_F))==12);
    record(near_zero);
    assert(selected==0);
    for (int i=-100000;i<=100000;++i) {
        const float h=matrix::wrap_2pi(float(i)*M_PI_F/100000.f);
        const int expected=int(12*h/(2.f*M_PI_F));
        selected=-1;
        record(h);
        assert(selected>=0 && selected<12);
        assert(selected==(expected==12 ? 0 : expected));
    }
    selected=-1;
    record(std::numeric_limits<float>::quiet_NaN());
    record(std::numeric_limits<float>::infinity());
    record(-.5f);
    assert(selected==-1);
}
"""
        with TemporaryDirectory() as work:
            exe=Path(work)/'sector_test'
            subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-x','c++',
                            '-','-o',str(exe)],input=code,text=True,check=True)
            subprocess.run([str(exe)],check=True)
