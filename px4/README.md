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
