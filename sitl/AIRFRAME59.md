# V-tail pusher performance and endurance study

**The simulated airplane and the proposed aircraft can have very different speed requirements.** This offline study asks whether a particular combination of weight, geometry, propulsion and battery assumptions can support the simulated survey speeds. It also compares how much observation time might remain after travelling out and back.

[Editable assumptions](airframe59.json) · [Component worksheet](parts55.json) · [Example results](screen59.json) · [Calculation](airframe59.py) · [Tests](test_airframe59.py)

## What the example shows

The light example has a 0.70 m wing span and a total mass of 2.48 kg. Under assumption set A, the **highest** calibrated survey airspeed in 17 of 37 passing [5.6 simulations](RESULTS56.md) fell below the calculated level-flight lift threshold of the proposed geometry. Under B, all 37 fell below it. The comparison uses the older generic airplane's speed readings. It cannot determine the actual aircraft's stall speed or explain why that airplane fell behind.

The table shows the longest estimated survey duration across the eight test speeds for each design. The two values in each cell use different assumptions about lift, drag and propeller efficiency. A is the more optimistic scenario. Neither is a measured bound.

| Example | Total mass | Still air, minutes A / B | Headwind on return, minutes A / B |
| --- | ---: | ---: | ---: |
| Light set | 2.48 kg | 11.1 / 6.7 | 10.9 / 6.4 |
| Heavier sensors | 2.85 kg | 8.3 / 4.9 | 8.1 / 4.7 |
| Larger pack | 2.78 kg | 16.4 / 10.1 | 16.2 / 9.9 |
| Heavy set | 3.15 kg | Exceeds study ceiling | Exceeds study ceiling |

The heavy combination exceeds the worksheet's hypothetical 3 kg ceiling. A third wind condition prevents the return at every speed in the grid, so no duration is reported. A missing duration means the screen could not support an estimate. It is different from a zero-length observation.

All component values are examples. The estimates compare assumptions and are unsuitable for setting aircraft limits, flight times or launch conditions. The study has no aircraft connection. PX4 still flies its own model.

## Reproduce the comparison

Run from the repository root with Python and NumPy installed. The first command checks the example output. The second includes every speed, motor and pack power, elapsed time and energy for each leg, plus the reasons a combination was excluded.

```bash
python3 sitl/airframe59.py | diff -u sitl/screen59.json -
python3 sitl/airframe59.py --details > my-study.json
python3 -m unittest discover -s sitl -p test_airframe59.py
```

To compare a design, copy both JSON input files. Keep the version field `raptorbench.airframe/1`. The output contains digests of the three parsed JSON inputs including the archived comparison. A spelling or formatting change that leaves the parsed object unchanged does not change its digest.

```bash
python3 sitl/airframe59.py --profile my-airframe.json --catalog my-parts.json --details > comparison.json
```

| Where to edit | What to provide |
| --- | --- |
| [Parts worksheet](PHYSICS55.md#compare-possible-parts-before-assembly) | Empty mass, measured component masses and positions, battery, electronics power, cycles, ambient temperature, density and motor efficiency. The worksheet supplies the centre of mass, protected charge and component loads. |
| `airframes` | Each entry selects battery, camera, scanner and computer IDs in order. Geometry fields override the worksheet's airframe fields for this entry only. Include a revised empty mass if changing the structure. |
| `polar` | Independent assumptions for maximum absolute wing and tail lift coefficients, zero-lift drag coefficients, span efficiency and propeller efficiency. Use measured curves to calibrate future versions. |
| `tail_chord_m`, `max_thrust_by_tas` | Panel chord and a table of true airspeed in m/s versus available thrust in N. Use data measured in the installed rear-propeller configuration. The tool interpolates between supplied points and refuses to extrapolate. |
| `motor_input_limit_w`, `pack_current_limit_a` | Independent electrical limits. Propeller efficiency applies to shaft power and motor efficiency to electrical input. |
| `tas_mps`, `bank_deg`, `one_way_m`, `winds` | Test true airspeeds, survey bank angle, length of each straight leg and steady winds. Positive along-track wind helps the outbound leg and opposes return. |
| `launch_and_landing_wh` | Fixed energy for launch and landing only. Travel is calculated separately, so the 5.5 worksheet's combined launch and recovery allowance is omitted. |

## Assumptions and outstanding measurements

- **Geometry.** The model uses the [5.5 mass distribution](PHYSICS55.md#editable-study-profile). Wing and tail positions act as ideal force application points. A static balance about the centre of mass gives the wing share of normal load as `(cg_x − tail_x) / (wing_x − tail_x)`. The tail provides the remainder. The horizontal half span in the original model becomes a panel length by dividing by the cosine of the cant. Panel force also includes this projection. No airfoil pitching moment, slipstream or thrust-line moment is modelled.
- **Steady motion.** Normal load is weight divided by the cosine of bank. The [lift equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/lift-equation/) gives the required coefficient for each surface. The [drag model](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/) adds a constant component to [induced drag](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/induced-drag-coefficient/) for each surface. The two tail panels are treated as a single unfolded wing for this approximation. Wind changes the travel time, while steady level power depends on true airspeed.
- **Speed evidence.** The archived survey minima and maxima come from [calibrated speed samples](speed_audit.py). For this low-speed comparison they approximate equivalent airspeed referenced to 1.225 kg/m³. The theoretical lift threshold has no operating margin. The counts concern only a lift comparison. They do not measure seconds in a speed band, steering authority, propulsion sufficiency or flight stability.
- **Power.** The motor must overcome drag at the stated true airspeed. Constant electronics loads include inference and assumed servo activity. The battery uses a fixed nominal voltage with internal resistance. The lower-current solution of `P = I (V − I R)` supplies the electrical demand. A negative discriminant rejects that point. Power drawn from capacity includes resistive loss. The [5.5 capacity model](physics55.py) accounts for battery age and temperature. Current, voltage and heating under changing load still need bench data.
- **Time.** The two transit legs hold a straight ground track at the same true airspeed, cancelling crosswind first. The survey is an equivalent time at the chosen bank and speed, assumed to finish at its starting point. The estimate deducts protected charge, the fixed launch and landing cost and both travel legs. It does not account for drift during survey, climbing, gusts, diversion, the actual route or an emergency return. The largest duration among the sampled points is a sensitivity result.
- **Hardware gap.** The optional centre-of-mass window defaults to unknown. A null `cg_ok` leaves balance unassessed. A numeric duration does not certify the centre of mass or the aircraft. Flight dynamics, V-tail stability, actuator response, launch and landing contact, and field endurance require separate validation. See [field checks](../FIELD_VALIDATION.md).

## Launch and battery scenario grid

[flight_grid59.py](flight_grid59.py) provides `run(group, seed)` for the campaign harness. Each seed selects a scenario and its input values with a private random generator. The component checks run offline with synthetic numbers. A pass means the expected response occurred, including a refusal when appropriate. These trials do not count as PX4 launches or aircraft tests.

| Group | Cases and checks |
| --- | --- |
| `launch` | Read back matching detector parameters, change the reported motor delay, disable the detector, shorten the disarm window or return to ground during takeoff. The check uses the application's launch monitor and distinguishes rejection reasons. |
| `launch` | Replay a belly slide with a randomized surface, mass, speed and slope. Require a finite stop and a friction energy bound. A plane descending away from the simulated flight path must produce no contact estimate. Check both signs of roll for wingtip overlap and clearance. |
| `battery` | Exercise sufficient charge, a percentage below the return floor, insufficient time to reserve, sustained rapid discharge or a gap that invalidates draw history. A triggered return must remain latched after a subsequent optimistic reading. |
| `battery` | Simulate age and cold loss, verify interpolation within an example capacity history and reject extrapolation beyond it. |

The tests also inject incorrect model outputs and missing recovery actions to check that the harness can report failure.

```bash
python3 -m unittest discover -s sitl -p test_flight_grid59.py
```
