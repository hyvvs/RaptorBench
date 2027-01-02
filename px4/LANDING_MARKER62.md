# Optional PX4 landing marker experiment

The [Navigator patch](landing-marker62.patch) targets the POSIX fixed-wing simulator built from PX4 v1.17.0 with the [existing landing changes](README.md#build-the-landing-comparison). The 6.2 campaign used the original simulator. Results from a rebuilt simulator belong in a separate experiment.

## What failed

In 6.2 cases 532 and 533, PX4 published two different `position_setpoint_triplet` messages in one simulation tick, at 75.245 s and 72.720 s respectively. The first repeated every field of the climb triplet from 1.260 s earlier except the publication timestamp. The second changed the loiter radius from 65 m to 85 m and made LAND the next valid setpoint. Mission item 2 gave way to item 3 in that tick. Neither ULog reported a dropout.

On completing the climb, `MissionBase::advance_mission` retains the current mission index for one step. `RtlDirectMissionLand::setActiveMissionItems` then processes `DO_LAND_START` (189). This marker has no position. The original code requests publication even though no setpoint changed. If Navigator processes the next position item before the clock advances, both publications can carry the same time.

The patch skips that one publication request when a conventional fixed-wing aircraft moves from the climb to the marker. It preserves any pending update, mission results, item logging and the following approach and LAND publications. It makes no changes to the clock or the evidence checks. An unrelated pending publication can still coincide with the approach.

[Case 773 in 6.1](../sitl/TELEMETRY62.md) had a different cause. At 102.320 s the climb started and the altitude changed from 528.493 to 534.345 m. PX4 can update altitude on entering a `LOITER_TO_ALT` orbit. The marker came later, at 104.280 s, followed by the approach at 104.330 s. This patch leaves that altitude transition unchanged.

## Build and test separately

Use a fresh disposable checkout at `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. Follow [Build the landing comparison](README.md#build-the-landing-comparison) through `sitl/prepare.py` with `PX4_SIM` set to this new checkout. From the Raptor Bench root run

```bash
set -e
git -C "$PX4_SIM" apply --check --whitespace=error-all "$PWD/px4/landing-marker62.patch"
git -C "$PX4_SIM" apply --whitespace=error-all "$PWD/px4/landing-marker62.patch"
RAPTOR_HOME_TEST_ROOT="$PX4_SIM" python3 -m unittest -v sitl.test_marker62
make -C "$PX4_SIM" px4_sitl_default
sha256sum "$PX4_SIM/build/px4_sitl_default/bin/px4"
```

The native test compiles the patched publication logic with and without the platform guards. It checks pending updates, vehicle type, VTOL status, work items and position commands. The separate timeline test checks that conflicting records still fail. For flight comparisons, record the new binary hash, retain each ULog and verify the approach and LAND transitions as well as the absence of the repeated climb publication. A successful rerun alone cannot identify a timing fix.
