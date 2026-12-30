# PX4 final approach candidate

The [patch](rtl-final.patch) targets the Navigator sources in PX4-Autopilot v1.17.0, commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. Raptor Bench does not install firmware. The change is separate from the Python app, external mode and the older, more general `sitl/compare_return.py` experiment.

In the baseline SIH flight, LAND inherited a point near the earlier return climb. PX4 already computes the ideal tangent exit from a loiter with cross-track exit enabled. The candidate remembers whether the preceding RTL item was a cross-track approach orbit leading to LAND. It copies the current tangent position to the previous setpoint only when a conventional fixed-wing aircraft transitions directly to that LAND item. It requires valid current POSITION and next LAND setpoints and a matching landing coordinate. A fresh activation clears the one-step memory. The event marker is `RB_RTL_APPROACH_TANGENT`.

The patch changes the **horizontal start of final**. It does not tune longitudinal energy control, command a particular touchdown point independently of PX4 or correct the height estimate. Correct lateral tracking can coincide with a large touchdown miss. The source change is a candidate for review and simulation. It has no hardware validation or upstream acceptance.

## Low-height control candidate

The [one-line low-height patch](low-height.patch) targets the same PX4 tag. On final, the fixed-wing mode manager requests low-height altitude tracking. In this revision `updateLongitudinalControlConfiguration` copied the numeric limits and speed weight but left `enforce_low_height_condition` at its default. This meant that specifying a lower time constant scale alone did not establish the response. The change copies this Boolean on each configuration update, including when the request clears. It does not change the separate underspeed protection flag or modify any parameters.

The distinction matters for comparisons. The first four 5.0 ULogs reported a 5.0 s TECS altitude time constant throughout the screened part of final, even when the requested parameter scale implied 1.5 s or 1.0 s. Inspect the logged controller state to verify that the request has taken effect. The flag may also be used during other phases such as an early landing configuration. Review these transitions separately before considering firmware changes. The test is specific to the simulator.

## Reproduce with a disposable simulator

Follow the [PX4 build prerequisites](../sitl/README.md#reproduce-on-linux). Use an untouched v1.17.0 checkout with submodules. From the Raptor Bench root run

```bash
export PX4_SIM=../px4-rb-candidate
git clone --branch v1.17.0 --depth 1 --recurse-submodules https://github.com/PX4/PX4-Autopilot.git "$PX4_SIM"
test "$(git -C "$PX4_SIM" rev-parse HEAD)" = d6f12ad1c4f70ad3230afd7d86e971421e02fef4 || exit 1
git -C "$PX4_SIM" apply --check --whitespace=error-all "$PWD/px4/rtl-final.patch"
git -C "$PX4_SIM" apply --whitespace=error-all "$PWD/px4/rtl-final.patch"
python3 sitl/prepare.py "$PX4_SIM"
make -C "$PX4_SIM" px4_sitl_default
python3 sitl/mission.py "$PX4_SIM/build/px4_sitl_default" --weak-track --descent-test
python3 sitl/mission.py "$PX4_SIM/build/px4_sitl_default" --weak-track --descent-test --higher-approach
python3 sitl/mission.py "$PX4_SIM/build/px4_sitl_default" --weak-track --tight-descent-test --higher-approach
```

Keep each trial directory, including failures. Confirm that the event marker occurred, then inspect the independent approach, first contact, slide and stop results. All measurements and settings belong to SIH airplane 10041. Use a separate clean checkout for each alternative. Do not combine the two Navigator modifications.


### Compare the logged altitude response

Use another disposable checkout prepared with the Navigator patch above. From the Raptor Bench root, apply the additional low-height change and rebuild. Keep the same simulated orbit, contact location, control parameters and limits as the last command above.

```bash
git -C "$PX4_SIM" apply --check --whitespace=error-all "$PWD/px4/low-height.patch"
git -C "$PX4_SIM" apply --whitespace=error-all "$PWD/px4/low-height.patch"
make -C "$PX4_SIM" px4_sitl_default
python3 sitl/mission.py "$PX4_SIM/build/px4_sitl_default" --weak-track --tight-descent-test --higher-approach
python3 sitl/validate.py path/to/printed-trial --check-altitude-response
```

The last check requires the actual TECS response as well as a passing flight. An unpatched or different configuration may finish the geometric test while failing the supplementary response check.

## Terrain-relative final

The 5.2 experiments combine the preceding two changes with [terrain-final.patch](terrain-final.patch). The application’s Hand + belly option checks for PX4 terrain mode 2, which references the glide and flare to estimated terrain. The [PX4 parameter reference](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#fw-lnd-useter) distinguishes this from mode 1, which uses this estimate only for flare. The app reads the settings. It cannot change them or prove which firmware is installed.

**Why change the last part of the flight?** On the earlier blocked-route return the logged LAND altitude was 1.83 m above the SIH ground plane. The aircraft was still over 2 m high at the horizontal aim point. Even after switching to a terrain reference, the altitude controller can lag a descending reference.

**How the candidate works**

1. PX4 calculates the nominal straight glide as before. The correction requires automatic Return, a conventional fixed-wing aircraft, a valid previous setpoint, terrain mode 2, both terrain abort conditions, disabled timed wheel touchdown and a valid positive bottom distance.
2. The patch estimates how far the controller will lag behind a constant descent. In this PX4 revision the requested climb rate includes the altitude error divided by its time constant, plus a fraction of the reference vertical speed. The estimated lag is the low-height time constant multiplied by one minus the configured height-rate feedforward, clipped to zero through one second. The nominal descent rate comes from the landing airspeed and glide angle.
3. The vertical adjustment is their product, capped at 0.5 m. The first 20% of the straight glide has no correction. It ramps in between 20% and 60% progress and stays bounded until flare. The app does not move the aim point. The firmware retains its level-until-intercept rule, existing control gains, flare trigger and direct flare-rate logic.

The optional patch changes the PX4 fixed-wing mode manager. The conditions apply even outside Raptor Bench on any controller built with this patch. The station checkbox does not install firmware. The control code has no access to the simulator truth used for scoring. The flight test uses a simulated downward range sensor over a flat surface. The 0.5 m cap is an experimental design choice. It cannot establish an appropriate correction for other aircraft, winds or terrain.

**Rejected alternatives** · An early experiment changing the height-rate gain across the whole mission exceeded flight limits. Limiting full feedforward to final still produced severe undershoots in six SIH flights. The final candidate excludes both gain changes. See [the development record](../sitl/README.md#development-record).

### Simulator changes in 5.5

The SIH installer now includes [seeded 3D wind](../sitl/sih_wind.hpp) and [contact resistance](../sitl/sih_surface.hpp) for POSIX simulation. Rebuild the simulator when either header changes. These experimental forces are confined to the simulator. The airframe sensitivity cases change only the local child process. See the [5.5 campaign](../sitl/CAMPAIGN55.md).

### Simulator changes in 5.4

The [repeated campaign](../sitl/README.md#flight-tests-in-54) retains the pinned PX4 source and three landing patches. It adds one [airspeed validator patch](airspeed-sector.patch) and the simulator preparation step below. The [mission fixture](../sitl/mission.py) starts each SIH process with its own parameter storage. The new comparison uses a 0.6 m minimum flare height and a 4° minimum flare pitch. The [wind audit](../sitl/wind_report.py) verifies both values from the actual ULog along with the flare time, requested sink and speed weight. These values apply to the simulated airplane only. The app does not install firmware or upload these settings.

The simulator [installer](../sitl/home_filter.py) verifies the two pinned Commander source files before applying a build-guarded [home elevation filter](../sitl/home_filter.hpp). It uses fresh paired pressure and GPS samples, subtracts common vertical travel and smooths both residuals using seconds. This avoids applying an unsmoothed pressure sample against one noisy GPS fix, or lagging only the pressure channel through a climb. The PX4 correction threshold, sensor validity gate, 120 s correction window and mission guards remain in force. The new comparison is compiled only in this POSIX SITL build with SIH enabled. It affects Commander in that disposable build. Rebuild before repeating the 5.4 campaign. The earlier series retain their original evidence.

**Airspeed scale sampling.** One PX4 process stopped on a 12-element vector assertion during final approach. The compiled airspeed validator uses two such vectors for course sectors. A tiny negative angle can wrap to exactly 2π in float arithmetic. The previous index expression then returns 12 for a vector indexed from 0 to 11. The patch checks for invalid angles and maps the rounded endpoint back to sector zero. It preserves the scale checks, flight limits and debug assertions. This patch changes any firmware built from the patched source. Keep it confined to the disposable test build.

The [native regression](../sitl/test_airspeed_sector.py) compiles the pinned angle wrapper and installed sector calculation. It reproduces index 12 with the original calculation, checks the boundary, rejects invalid angles and compares 200,001 directions with the nominal sector mapping. The interrupted log does not include the exact offending input. The test demonstrates a concrete defect and correction, with the original stop retained in the flight records.

### Simulator changes in 5.3

The wind campaign reuses the same three landing patches. Rebuild the simulator using the current [preparation script](../sitl/prepare.py). It adds fixed-wing air-relative velocity to the SIH model and simulated airspeed, installs a one-shot release check and keeps the POSIX SITL gyro work interval stable across arming. This is a disposable test build. The timer change is guarded for POSIX SITL and preserves the armed reset and calibration lockout.

The [5.3 campaign](../sitl/README.md#wind-and-sensor-tests-in-53) compares flare time and speed weighting in that simulator only. The app reads back the values during terrain-relative launch review. The changes do not flash firmware or write settings to a flight board.

### Build the landing comparison

Use a fresh disposable PX4 checkout at the pinned revision above with submodules initialized. Set `PX4_SIM` to that directory. Run from the Raptor Bench repository root.

```bash
test "$(git -C "$PX4_SIM" rev-parse HEAD)" = d6f12ad1c4f70ad3230afd7d86e971421e02fef4 || exit 1
for change in rtl-final low-height terrain-final airspeed-sector
do
    git -C "$PX4_SIM" apply --check --whitespace=error-all "$PWD/px4/$change.patch" || exit 1
    git -C "$PX4_SIM" apply --whitespace=error-all "$PWD/px4/$change.patch" || exit 1
done
python3 sitl/prepare.py "$PX4_SIM"
make -C "$PX4_SIM" px4_sitl_default
```

See the [mission series](../sitl/README.md#repeated-landings-in-52) for the comparison procedure. The audit reconstructs the TECS gain during both survey and descent, checks the requested glide against the terrain and range measurements and compares it with an uncorrected glide. The same checks evaluate touchdown, slide and stop separately. A configuration value alone cannot establish that the autopilot used the intended guidance.
