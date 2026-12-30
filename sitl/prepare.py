"""Install a simulation-only fixture in a disposable PX4 v1.17.0 source checkout."""
from pathlib import Path
import sys
import shutil
if __package__:
    from .stable_timer import install
    from . import home_filter
else:
    from stable_timer import install
    import home_filter

HERE = Path(__file__).resolve().parent

def prepare(root):
    install(root)
    home_filter.install(root)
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
    # Upgrade a previously prepared 5.2 fixture without touching the
    # dynamics of the other airframes. Use the same air-relative velocity
    # for the wings, fuselage, tail and the simulated pitot measurement.
    code = source.read_text()
    wind = '#include "sih_wind.hpp"'
    if wind not in code:
        start = code.index('void Sih::generate_fw_aerodynamics(')
        end = code.index('void Sih::generate_ts_aerodynamics()',start)
        force = '_q_E.rotateVectorInverse(_v_E)'
        sensor = '_v_E.norm() + generate_wgn() * 0.2f'
        if code[start:end].count(force)!=1 or code.count(sensor)!=1:
            raise ValueError('Unexpected SIH velocity expressions')
        velocity = ('(_v_E - _R_N2E * rb_sitl::wind(_last_run, -_lpos(2)))')
        code = code[:start]+code[start:end].replace(force,
            '_q_E.rotateVectorInverse(_vehicle == VehicleType::FixedWing ? '+velocity+' : _v_E)')+code[end:]
        source.write_text(code.replace(include,include+'\n'+wind)
            .replace('// regardless of vehicle type, body frame, etc this holds as long as wind=0',
                     '// Match the fixed-wing aerodynamic wind field at the pitot.')
            .replace(sensor,'(_vehicle == VehicleType::FixedWing ? '+velocity+
                     ' : _v_E).norm() + generate_wgn() * 0.2f'))
    code=source.read_text()
    surface='#include "sih_surface.hpp"'
    if surface not in code:
        marker='ground_force_E = -down_u * sum_of_forces_E * down_u;'
        if code.count(marker)!=1 or code.count(wind)!=1:
            raise ValueError('Unexpected fixed-wing SIH ground contact')
        source.write_text(code.replace(wind,wind+'\n'+surface).replace(marker,marker+"""
            if (_vehicle == VehicleType::FixedWing) {
                ground_force_E += _R_N2E * rb_sitl::resistance(_MASS, force_down, dt, _v_N);
            }"""))
    shutil.copyfile(HERE/'sih_surface.hpp',folder/'sih_surface.hpp')
    shutil.copyfile(HERE/'sih_wind.hpp',folder/'sih_wind.hpp')
    shutil.copyfile(HERE/'sih_fixture.hpp',folder/'sih_fixture.hpp')
    shutil.copyfile(HERE.parent/'ros2/raptor_px4/src/guidance.hpp',folder/'rb_guidance.hpp')

if __name__ == '__main__':
    prepare(Path(sys.argv[1]).resolve())
