# Raptor Bench 5.5 · Airframe, landing and power experiments

**Two models answer different questions.** The aircraft that flies in the PX4 campaign is the 10041 SIH airplane. A separate, editable V-tail pusher model asks how a *provisional* shape, payload and power system would behave under selected assumptions using that airplane’s recorded motion and controls. The latter is a sensitivity study. It has no connection to an aircraft or power module. No replay score changes mission acceptance.

## Reproduce an analysis

Use the repository’s [PX4 simulator build](../px4/README.md#build-the-landing-comparison), NumPy and pyulog. Run from the repository root, pointing the command at a retained trial directory or directly at its single ULog.

```bash
python3 sitl/physics55.py path/to/trial --surface wet_grass --slope-deg 1 \
    --payload-kg 0.4 --ambient-c 8 --cycles 125 --seed 23 > sensitivity.json
(cd sitl && python3 -m unittest -v test_physics55)
```

A trial directory must contain exactly one `log/*/*.ulg`. A path-based analysis records the SHA-256 digest. A caller that has already opened the ULog can use `analyse(log, ...)` to avoid parsing it twice. In that case the caller retains responsibility for matching the original digest. If filtering topics, include all names in `physics55.TOPICS`.

- `complete` means the needed telemetry and parameter evidence were present. It does not imply a successful mission, a feasible airframe or a valid landing site.
- `partial` retains usable evidence and lists omissions. A flight ending before touchdown has no confirmed landing statistics. A stopped motor and missing data have different meanings.
- `missing` means that no relevant evidence was available. The tool exits nonzero on incomplete evidence. The model also reports an unresolved surface stop separately if the observed approach fails to intersect the proposed plane or slides beyond the integration window.

## Compare possible parts before assembly

The optional [parts worksheet](parts55.json) contains anonymous, hypothetical components. It starts with a 0.70 m span, 0.90 m length and a 3 kg study ceiling. These numbers describe an early design idea. The worksheet makes no assertion about allowable mass, equipment compatibility, detection accuracy or safe operating speed.

Run the following command at the repository root, then open `parts.html` in a browser. Use the four menus to narrow the 16 combinations. Each combination has one row per aerodynamic assumption. The example IDs B1, C1, L1 and P1 give a payload of 0.41 kg and total mass of 2.48 kg. B2, C2, L2 and P2 reach 3.15 kg, which exceeds the provisional ceiling by 0.15 kg. The page highlights combinations outside the entered constraints and leaves them visible for comparison.

```bash
python3 sitl/parts55.py --html parts.html > comparison.json
```

Copy `sitl/parts55.json` into a working file such as `my-parts.json`. Replace the examples and rerun with `--catalog my-parts.json`. Use a unique ID for each option in a group. Include mounts and cables in the relevant component mass.

| Input | Meaning |
| --- | --- |
| `airframe.empty_kg` | Everything except the four groups. Include structure, propulsion, servos, controller, link and navigation equipment. |
| `mass_kg`, `x_m` | Weighed component mass and longitudinal mount position in metres. The empty aircraft centre is zero and forward is positive. Payload excludes the battery. |
| `study.cg_window_m` | Optional lower and upper centre-of-gravity bounds, for example `[-0.01, 0.02]` to test the input. Supply measured engineering limits when available. `null` leaves balance unassessed. |
| `watts`, `base_w`, `inference_w` | Average camera or scanner electrical power, and computer baseline plus additional inference power. Include regulator losses. |
| `pack`, `study.cycles`, `study.ambient_c` | Battery inputs defined below. The cycle count and ambient temperature apply across all combinations. |
| `price`, `study.currency`, `study.price_ceiling` | Optional costs in one currency for the four selected components. Missing prices keep the total unknown. The table puts combinations without known violations first, then sorts by known cost and mass. |

Use the following commands to export one set of components and replay it against a retained ULog. The order of IDs is battery, camera, lidar, computer. Export works even for a rejected study case so that the cause can be examined. The file contains the airframe, payload mass, pack, electrical loads, cycles and temperature. Explicit replay command options override the file.

```bash
python3 sitl/parts55.py --select B1 C1 L1 P1 --profile-out chosen.json > choice.json
python3 sitl/physics55.py path/to/trial --profile chosen.json > replay.json
(cd sitl && python3 -m unittest -q test_parts55 test_physics55)
```

**Reading the speed and time estimates.** The worksheet rearranges the [lift equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/lift-equation/) for steady, level flight. For mass `m`, density `rho`, wing area `S` and an assumed lift coefficient `CL`, the displayed speed is `sqrt(2 m g / (rho S CL))`. The real lift curve, maximum lift coefficient and available thrust are unknown. This calculation cannot establish stall speed, cruise speed or whether the aircraft can fly. The two example cases illustrate how sensitive the estimate is to the assumptions. They do not form confidence bounds.

Given a hypothetical [lift-to-drag ratio](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/lift-to-drag-ratio/), electrical propulsion power is `weight × speed / (L/D × efficiency)`. The worksheet adds continuous electronics, servo activity and nominal-voltage battery resistance losses. It subtracts the starting charge shortfall, protected reserve and a fixed launch and recovery allowance from estimated pack capacity. This allowance includes all non-survey energy at the pack. An exhausted budget yields zero survey time and a failed energy check. `usable_footage_fraction` is an assumed share of that time. The ULog replay below instead applies the recorded control history and accepts evidence of usable seconds separately. Neither command modifies PX4 or changes an existing flight.

## What changes during PX4 simulation

The pinned [10041 SIH definition](https://github.com/PX4/PX4-Autopilot/blob/d6f12ad1c4f70ad3230afd7d86e971421e02fef4/ROMFS/px4fmu_common/init.d-posix/airframes/10041_sihsim_airplane) models an airplane of 0.30 kg with a 6 N maximum thrust setting. Its [fixed-wing aerodynamics](https://github.com/PX4/PX4-Autopilot/blob/d6f12ad1c4f70ad3230afd7d86e971421e02fef4/src/modules/simulation/simulator_sih/sih.hpp) use a 0.86 m span, 0.21 m mean chord and conventional elevator and fin. This distinction matters because a 3 kg upper weight assumption is ten times the simulated reference mass.

| Input | Effect in the running simulator |
| --- | --- |
| Airframe experiment | `sih_params(seed)` varies mass and its tensor of inertia together by up to 2%, and independently varies thrust and linear damping by up to 2% and the motor time constant by up to 10%. The result records the actual initial SIH values. Pass `expected_params=sih_params(seed)` to check the settings against the log. |
| Surface experiment | [The optional SIH ground force](sih_surface.hpp) uses a surface-specific kinetic coefficient, normal force and speed. It limits resistance to the impulse required for stopping within the step. The ordinary aerodynamic drag remains active. |
| Other cases | The original SIH geometry and surface apply unless that scenario explicitly enables the experiment. A seed or surface passed only to the analysis command never modifies an existing flight. |

The SIH aircraft does not inherit the proposed V-tail, payload, wing geometry, servo response, contact compliance, surface slope or electrothermal model. Those belong to the following independent replays.

## Editable study profile

The default geometry illustrates a 0.90 m fuselage, 0.70 m rectangular wing span and raised rear propeller. Total mass is the sum of an assumed 1.65 kg empty mass, 0.42 kg pack and the chosen payload. These are placeholders. The payload is provisionally split 30%, 50%, 20% among cameras, scanner and computer. Change the data once component masses and mounts are known. Supply `--profile study.json` with any subset of the fields in the [Airframe, Battery and Loads definitions](physics55.py). An example profile for testing the reader follows.

```json
{
  "airframe": {"span_m": 0.8, "chord_m": 0.22, "empty_kg": 1.7},
  "battery": {"nominal_wh": 51.8, "capacity_history": [[0, 51.2], [100, 48.6]]},
  "loads": {"computer_base_w": 5.5, "inference_w": 6.0}
}
```

Example history numbers are fictional. Use independently measured pack energy at comparable temperature and load. A supplied history linearly interpolates between measured cycles and rejects extrapolation. Without a history the model uses an illustrative linear loss per cycle. The cold correction below 20 °C is a separate sensitivity.

- `twin` reports mass, a longitudinal centre-of-mass estimate, the pitch inertia of the point-mass mounts, wing loading and lift coefficient required in level flight at a reference 15 m/s. The latter has no measured lift curve against which to compare. It cannot establish stall speed. The origin is a hypothetical belly contact under the empty-airframe centre, with forward-positive longitudinal coordinates.
- `energy.response` projects logged pitch and yaw requests onto paired panels at the selected V-tail angle. It checks normalized travel saturation, applies rate and lag limits and records displacement. This comparison uses idealized linkages and the SIH control history. It cannot establish aerodynamic authority or stability.
- Control and power calculations use recorded normalized actuator output where available, or motor and servo setpoints when those are the available streams. Per the pinned ActuatorMotors definition, an individual NaN motor value means disarmed. The estimated duration of this signal is reported. Missing streams, non-finite servo data, infinite motor commands and extended gaps reject energy analysis.

## Landing interpretation

`landing.observed` uses SIH ground truth after the first LAND setpoint. It interpolates velocity 10 cm above the reference plane, identifies the first downward ground crossing at zero, checks that the aircraft settled and integrates the local horizontal path. It records horizontal deceleration over 100 ms windows, subsequent excursions more than 3 cm above the plane and the contact and final orientations. These values may differ from the main campaign’s less frequent global contact samples.

`landing.model` uses the 10 cm velocity as a proxy for the incoming velocity at a locally tilted plane through the observed contact. A positive slope rises in the direction of travel. Projecting the velocity onto its normal and tangent separates impact from sliding. Mean compression force assumes constant deceleration over a nominal surface stroke. Energy, rebound and friction work are estimates. The model integrates a sliding point mass, an illustrative localized increase in resistance and a linear drag term. It omits surface deformation, changes in attitude during bounce, lift during the slide, snagging geometry and structural damage.

| Surface | Kinetic coefficient | Restitution | Compression stroke |
| --- | ---: | ---: | ---: |
| Short grass | 0.33 | 0.18 | 18 mm |
| Long grass | 0.42 | 0.08 | 45 mm |
| Wet grass | 0.18 | 0.12 | 20 mm |
| Dry soil | 0.47 | 0.24 | 12 mm |
| Sand | 0.56 | 0.06 | 38 mm |
| Gravel | 0.53 | 0.28 | 8 mm |

All table values are synthetic. The replay varies friction by ±10% around each centre using the seed. Compare surfaces at the same seed. The SIH contact force uses the unperturbed coefficient. Modelled stopping distance along a slope and measured horizontal travel in SIH are distinct quantities.

`contact_clearance` rotates the hypothetical wing tips, V-tail tips and full propeller disk into the measured contact attitude. Negative values mean overlap with the assumed plane at that instant. This highlights dimension conflicts. It cannot verify the blade position or actual contact.

## Energy and recording time

The [PX4 battery simulator](https://github.com/PX4/PX4-Autopilot/blob/d6f12ad1c4f70ad3230afd7d86e971421e02fef4/src/modules/simulation/battery_simulator/BatterySimulator.cpp) normally discharges by elapsed time and lacks a current sensor. `sih.battery` retains its observations separately.

`energy` uses a separate hypothetical pack. It resamples the armed interval on a grid no coarser than 100 ms. The nominal motor lag and thrust scale come from the ULog. Ideal disk power uses the measured simulated scalar airspeed as axial speed, the assumed propeller diameter and a fixed efficiency. The solver adds the controller, computer, survey inference, cameras, scanner, navigation and radio, storage and servo loads. It includes internal resistance loss at estimated nominal-voltage current. A single thermal mass exchanges heat with the surrounding air. Neither the motor nor the battery model includes a hardware performance map. A negative energy balance is reported as unmet demand.

Phase costs use PX4 navigation states. The external slot is the survey interval, including searching and any lost observations. `--usable-s` accepts independently reviewed seconds of usable footage. Unreviewed and zero-length observations leave watt-hours per usable minute undefined. The metric includes launch, return and landing costs.

At the end of survey the replay estimates cost for the selected recovery allowance using the 95th percentile of power observed to that point. The separate remaining-time projection assumes the average power for the logged interval. These are sensitivities, with no route, wind forecast or real battery validation. Neither figure changes a flight control decision.

## Measurements still needed

Obtain actual all-up mass and centre of gravity, aerodynamic and thrust data, actuator travel and latency, battery capacity over cycles, current and temperature traces, onboard compute and sensor loads, and synchronized high-rate contact data on representative surfaces. Compare new measurements against held-out cases before interpreting the replay as an aircraft model.
