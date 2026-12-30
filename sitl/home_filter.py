"""Install a GPS-cadence home drift comparison in a disposable PX4 v1.17.0 SIH tree.

Keep the upstream correction conditions, threshold, publication and timing
window. Only the inputs to that comparison change. Non-SIH builds retain
the original implementation.
"""
from hashlib import sha256
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_GUARD = ('#if defined(CONFIG_ARCH_BOARD_PX4_SITL) && defined(__PX4_POSIX) && '
          'defined(CONFIG_MODULES_SIMULATION_SIMULATOR_SIH)\n')
_END = '#endif // RB_SIH_HOME_FILTER\n'
_HASH = {
    'HomePosition.hpp': '048a3065cf85bc3b6412aa41734868d069cb1219066ec1f4bbd348700ed06b8f',
    'HomePosition.cpp': 'b627b8512ec51a9e9e42c1898a054bb9a6f00e3d6b654793e4d522368ead7a5d',
}


def _branch(sih, upstream=''):
    return _GUARD + sih + ('#else\n' + upstream if upstream else '') + _END


def _header(src):
    start = src.index('\tAlphaFilter<float> _lpf_baro')
    end = src.index('\tfloat _gps_vel_integral', start)
    src = src[:start] + _branch(
        '\trb_sitl::HomeFilter _rb_home{kLpfBaroTimeConst};\n'
        '\tfloat _rb_baro_alt{NAN};\n', src[start:end]) + src[end:]
    offset = '\tfloat _baro_gps_static_offset{0.f};\n'
    src = src.replace(offset, _branch('', offset))
    pos = src.index('using namespace time_literals;')
    return src[:pos] + _branch('#include "home_filter.hpp"\n') + src[pos:]


def _source(src):
    init = '\t_failsafe_flags(failsafe_flags) {}\n'
    src = src.replace(init, _branch(
        '\t_failsafe_flags(failsafe_flags) { PX4_INFO("RB_SIH_HOME_FILTER"); }\n', init))
    start = src.index('\t\tif (_last_baro_timestamp != 0)')
    end = src.index('\t\t_last_baro_timestamp =', start)
    src = src[:start] + _branch('\t\t_rb_baro_alt = baro_alt;\n', src[start:end]) + src[end:]

    # Feed the filter before the original takeoff window so the first noisy
    # GPS fix in flight cannot single-handedly determine the altitude offset.
    start = src.index('\t\tif (_param_com_home_en.get() && _gps_position_for_home_valid')
    end = src.index('\t\t\tconst float gps_alt =', start)
    gate = src[start:end]
    feed = """\t\tconst bool paired = _rb_home.update(now, vehicle_gps_position.timestamp, _last_baro_timestamp,
            _param_com_home_en.get() && _gps_position_for_home_valid && vehicle_gps_position.vel_ned_valid,
            static_cast<float>(_gps_alt), _rb_baro_alt, vehicle_gps_position.vel_d_m_s,
            _takeoff_time, _home_altitude_offset_applied);

"""
    ready = gate.replace('if (', 'if (paired && ', 1)
    stop = src.index('\t\t\tconst float gps_alt_with_home_offset', end)
    heights = """\t\t\tconst float gps_alt = _rb_home.gps();
\t\t\tconst float baro_alt_corrected = _rb_home.baro();
\t\t\t_gps_vel_integral = _rb_home.integrated();
"""
    return src[:start] + _branch(feed + ready + heights, src[start:stop]) + src[stop:]


def install(root):
    folder = Path(root) / 'src/modules/commander'
    changes = []
    # Validate both files before writing either one. A second preparation
    # accepts only the identical patch to the pinned upstream source.
    for name, transform in [('HomePosition.hpp', _header), ('HomePosition.cpp', _source)]:
        path = folder / name
        backup = folder / (name + '.rb-orig')
        current = path.read_text()
        original = backup.read_text() if backup.exists() else current
        if sha256(original.encode()).hexdigest() != _HASH[name]:
            raise ValueError(f'Unexpected {name}. Use a disposable PX4 v1.17.0 tree.')
        updated = transform(original)
        if current not in (original, updated):
            raise ValueError(f'Unexpected edits in {name}. Use a fresh PX4 tree.')
        if current != updated:
            changes.append((path, backup, original, updated))
    header = folder / 'home_filter.hpp'
    data = (_HERE / header.name).read_bytes()
    if not header.exists() or header.read_bytes() != data:
        header.write_bytes(data)
    for path, backup, original, updated in changes:
        if not backup.exists():
            backup.write_text(original)
        path.write_text(updated)
