"""Install a simulation-only fixture in a disposable PX4 v1.17.0 source checkout."""
from pathlib import Path
import sys
import shutil

HERE = Path(__file__).resolve().parent

def prepare(root):
    folder = root/'src/modules/simulation/simulator_sih'
    source,cmake = folder/'sih.cpp',folder/'CMakeLists.txt'
    original = source.read_text()
    include = '#include "sih_fixture.hpp"'
    if include not in original:
        needle = '\tgenerate_force_and_torques(dt);'
        if original.count(needle) != 1 or original.count('#include "sih.hpp"') != 1:
            raise ValueError("Unexpected SIH source, use PX4 v1.17.0.")
        if (folder/'sih.cpp.orig').exists():
            raise ValueError("Use a fresh disposable source tree.")
        shutil.copyfile(source,folder/'sih.cpp.orig')
        shutil.copyfile(cmake,folder/'CMakeLists.txt.orig')
        source.write_text(original.replace('#include "sih.hpp"', '#include "sih.hpp"\n'+include)
            .replace(needle,needle+"""
    if (_vehicle == VehicleType::FixedWing) {
        static rb_sitl::Fixture fixture;
        const float pulse = fixture.step(now);
        _Fa_E += _R_N2E * Vector3f(pulse * _MASS, 0.f, -0.30f * pulse * _MASS);
    }"""))
        with cmake.open('a') as f:
            f.write('\nset_source_files_properties(sih.cpp PROPERTIES COMPILE_OPTIONS "-std=gnu++17")\n')
    shutil.copyfile(HERE/'sih_fixture.hpp',folder/'sih_fixture.hpp')
    shutil.copyfile(HERE.parent/'ros2/raptor_px4/src/guidance.hpp',folder/'rb_guidance.hpp')

if __name__ == '__main__':
    prepare(Path(sys.argv[1]).resolve())
