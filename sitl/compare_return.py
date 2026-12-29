"""Opt-in experiment for a *second*, disposable PX4 v1.17.0 SIH build.

Compare the landing segment when RTL carries the final loiter exit forward.
Never modify flight firmware or an unrecognised source file.
"""
from hashlib import sha256
from pathlib import Path
import sys

SOURCE = "a044d9a65d6b06493721648bb90c340386db30faa18c095814540aeee91f130d"
ANCHOR = "\t\t\thandleLanding(new_work_item_type, next_mission_items, num_found_items);"
CHANGE = """#if !defined(CONFIG_ARCH_BOARD_PX4_SITL) || !defined(__PX4_POSIX)
#error "Raptor Bench landing experiment is for PX4 simulation only"
#endif
            // MissionBlock already calculated the tangent exit. Carry that
            // position into LAND instead of retaining the older RTL point.
            if (_mission_item.nav_cmd == NAV_CMD_LAND &&
                _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING &&
                !_vehicle_status_sub.get().is_vtol && pos_sp_triplet->current.valid &&
                pos_sp_triplet->current.type == position_setpoint_s::SETPOINT_TYPE_POSITION) {
                pos_sp_triplet->previous = pos_sp_triplet->current;
                PX4_INFO("RB_SIH_USE_FINAL_TANGENT");
            }
"""

def apply(root):
    if not (root/'src/modules/simulation/simulator_sih/sih_fixture.hpp').is_file():
        raise ValueError('Prepare a disposable Raptor Bench SIH checkout first.')
    source = root/'src/modules/navigator/rtl_direct_mission_land.cpp'
    raw = source.read_bytes()
    if sha256(raw).hexdigest() != SOURCE or raw.decode().count(ANCHOR) != 1:
        raise ValueError("Use the original PX4 v1.17.0 navigator in a fresh test checkout.")
    with source.with_suffix('.cpp.orig').open('xb') as backup:
        backup.write(raw)
    source.write_text(raw.decode().replace(ANCHOR,CHANGE+ANCHOR))

if __name__ == '__main__':
    apply(Path(sys.argv[1]).resolve())
