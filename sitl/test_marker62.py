"""Exercise the optional Navigator patch separately from the campaign grader."""
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __package__:
    from .ulog_timeline import TopicView
else:
    from ulog_timeline import TopicView


class TripletEvidence(unittest.TestCase):
    def test_conflicting_publications_still_fail(self):
        # Minimal reproductions of the two distinct conflicts. Never drop a
        # triplet by comparing it to the previous, differently timed payload.
        name = 'position_setpoint_triplet'
        for stamp, field, values in (
                (75245000, 'previous.valid', [False, False, True]),
                (72720000, 'previous.valid', [False, False, True]),
                (102320000, 'current.alt', [528.49292, 534.34473])):
            stamps = [stamp - 1260000, stamp, stamp][-len(values):]
            data = {'timestamp': stamps, field: values}
            log = SimpleNamespace(get_dataset=lambda _: SimpleNamespace(data=data))
            with self.subTest(stamp=stamp), self.assertRaisesRegex(
                    ValueError, f'Conflicting {name} timestamp in {field} at {stamp} us'):
                TopicView(log).read(name)


@unittest.skipUnless(os.environ.get('RAPTOR_HOME_TEST_ROOT'), 'Optional PX4 source copy')
class NavigatorMarker(unittest.TestCase):
    def test_patched_publication_guard(self):
        # Only read the checkout. Exercise the real method tail, including its
        # work-item transition, with counters in place of other PX4 modules.
        nav = Path(os.environ['RAPTOR_HOME_TEST_ROOT']) / 'src/modules/navigator'
        source = nav / 'rtl_direct_mission_land.cpp'
        patch = Path(__file__).resolve().parents[1] / 'px4/landing-marker62.patch'
        with TemporaryDirectory() as work:
            copy = Path(work) / source.name
            copy.write_bytes(source.read_bytes())
            if 'const bool climb_marker =' not in copy.read_text():
                subprocess.run(['patch', '--batch', '--forward', '--fuzz=0', '--silent',
                                str(copy)], input=patch.read_bytes(), check=True)
            code = copy.read_text()
            begin = code.index('issue_command(_mission_item);', code.index(
                'void RtlDirectMissionLand::setActiveMissionItems()'))
            tail = code[begin:code.index('\n}', begin)]
            block = (nav / 'mission_block.cpp').read_text()
            begin = block.index('{', block.index('MissionBlock::item_contains_marker('))
            marker = block[begin:block.index('\n}', begin)+2]
            harness = HARNESS.replace('/* marker */', marker).replace('/* tail */', tail)
            exe = Path(work) / 'test'
            for flags in ([], ['-D__PX4_POSIX'], ['-DCONFIG_ARCH_BOARD_PX4_SITL'],
                          ['-D__PX4_POSIX', '-DCONFIG_ARCH_BOARD_PX4_SITL']):
                with self.subTest(flags=flags):
                    subprocess.run(['g++', '-std=c++14', '-Wall', '-Wextra', '-Werror',
                                    *flags, '-x', 'c++', '-', '-o', str(exe)],
                                   input=harness, text=True, check=True)
                    subprocess.run([str(exe), str(int(len(flags) == 2))], check=True)


HARNESS = r"""
#include <cassert>
enum WorkItemType { WORK_ITEM_TYPE_DEFAULT, WORK_ITEM_TYPE_CLIMB };
enum MissionType { MISSION_TYPE_MISSION };
enum { NAV_CMD_DO_LAND_START=189, LAND=21, LOITER_TO_ALT=31 };
struct mission_item_s { int nav_cmd; };
bool item_contains_marker(const mission_item_s &item) /* marker */
struct vehicle_status_s {
    enum { VEHICLE_TYPE_FIXED_WING = 2 };
    int vehicle_type;
    bool is_vtol;
    vehicle_status_s get() const { return *this; }
};
struct Navigator {
    bool dirty;
    int updates = 0;
    void set_position_setpoint_triplet_updated() { dirty = true; ++updates; }
};
int commands, resets, results, published;
void issue_command(mission_item_s) { ++commands; }
void reset_mission_item_reached() { ++resets; }
void set_mission_result() { ++results; }
void publish_navigator_mission_item() { ++published; }
void run(WorkItemType &_work_item_type, WorkItemType new_work_item_type,
         mission_item_s _mission_item, vehicle_status_s _vehicle_status_sub,
         Navigator *_navigator) {
    (void)_vehicle_status_sub;
    MissionType _mission_type = MISSION_TYPE_MISSION;
    /* tail */
}
int main(int, char **argv) {
    const bool sitl = argv[1][0] == '1';
    for (int mask=0; mask<32; ++mask) {
        const bool fixed = mask & 1, vtol = mask & 2, dirty = mask & 4;
        const bool climb = mask & 8, next_climb = mask & 16;
        const vehicle_status_s status{fixed ? 2 : 1, vtol};
        const auto next = next_climb ? WORK_ITEM_TYPE_CLIMB : WORK_ITEM_TYPE_DEFAULT;
        const int items[] = {NAV_CMD_DO_LAND_START, LOITER_TO_ALT, LAND};
        for (int cmd : items) {
            Navigator nav{dirty};
            auto old = climb ? WORK_ITEM_TYPE_CLIMB : WORK_ITEM_TYPE_DEFAULT;
            commands = resets = results = published = 0;
            run(old, next, {cmd}, status, &nav);
            assert(old == next);
            assert(commands == 1 && resets == 1 && results == 1 && published == 1);
            const bool omit = sitl && fixed && !vtol && climb && !next_climb && cmd == 189;
            assert(nav.updates == (omit ? 0 : 1));
            assert(nav.dirty == (dirty || !omit));
        }
    }
}
"""

if __name__ == '__main__':
    unittest.main()
