# Offline Livox tests in Raptor Bench 5.5

The test asks whether the reader rejects bad data and how much of a synthetic scene the scanner can support. **A passing test can include a missed obstacle.** One scene deliberately positions a thin wire between the beams. The test passes only if the missing returns leave the forward sector unknown. A real wire with a reflective background could still be missed even where other samples support a positive range.

## Reproduce the 240 cases

From the repository root with Python and NumPy installed, run the following commands. The second command writes one JSON record per seed. Its exit status is nonzero if any case fails its stated expectation.

```bash
python3 -m unittest discover -s sitl -p test_lidar55.py
python3 sitl/lidar55.py --seed 0 --count 240 > lidar240.jsonl
```

In Python, `from sitl import lidar55` followed by `lidar55.audit(7)` reproduces the first between-beam miss. A seed selects a scene, weather and transport event, then drives the noise and dropout generator. Seeds 0–239 cover ten scenes, three weather settings and eight stream events once per combination. Later seeds repeat the combinations with new draws.

## What goes through the application

1. The [offline generator](lidar55.py) intersects a fan of rays with geometry in level coordinates. It generates two noisy 10 Hz sweeps with device timestamps, point offsets, coordinates in metres and tags. Each sweep has 288 azimuths and 13 slopes. The acquisition spans 95 ms. The virtual terrain, pole and canopy tests vary the sensor's roll and pitch.
2. The [Livox input module](../app/livox_input.py) receives synthetic objects with the fields it reads from Driver 2 messages. The test checks that one frame alone cannot start the stream. It decodes both clouds and checks continuity.
3. The [application's horizon calculation](../app/horizon_scan.py) processes the second cloud. This test uses 72 sectors, a 30 m slant limit, 10 m inner exclusion, 2 m cells, a 0.85 m vertical half-band and 0.15 m spatial allowance. These fixture values allow the dense reference to support every sector. They do not set flight parameters.
4. The stream then receives the transport challenge, reusing the second cloud's points. The checks cover uninterrupted timing, sequence loss, stale data, replayed device time, publisher changes, inconsistent point count, excessive delivery delay and a different sensor ID. Sequence loss and stale data require two fresh frames and a new generation. Other injected faults must stay latched.

## What the camera and LiDAR cannot infer

The [camera experiments](VISION55.md) and this LiDAR replay run independently. These tests use no ROS network, vehicle transport, physical scanner or PX4 guidance. The ray fan is a controlled sampling grid. The real scan pattern, alignment, motion during acquisition, airframe shadows, dew, sunlight, precipitation scattering, wet surfaces, synchronized poses and actual return statistics still need measurements on hardware. A blocked or unsupported sector does not establish that the aircraft can steer around a hazard.

The clear, mist and rain profiles apply progressively stronger synthetic round-trip attenuation and radial noise. The standard deviations are 12, 26 and 45 mm, with errors clipped to ±130 mm. Low signal produces nonzero tags, and natural scenes may lose weak pulses. These are sensitivity tests whose coefficients have no manufacturer or field calibration.

## Reading the evidence

| Scene | What a passing case demonstrates |
| --- | --- |
| Reference cylinder | Dense returns from a 40 m fixture support a sampled bound beyond 27 m in each sector. |
| Blind sector | Missing forward beams leave a gap even when other sectors are sampled. |
| Low signal | Tagged echoes can restrict the corridor without authorizing any positive range. |
| Ridge, pole, canopy | A bank, a 34 cm diameter cylindrical pole or a porous ellipsoid produces a forward contact. The supported bound stops short of that contact. |
| Wire | A horizontal 5 cm diameter wire at beam height produces a contact near 17 m. |
| Wire gap | Raising that wire by 21 cm causes every beam to miss. There is no background return. |
| Overhang | An overhead contact restricts the upper band and the unrestricted horizontal check, while the level-specific band excludes that contact. |
| Open sky | Exact nulls cannot authorize clearance. |

`outcome` reports whether startup, scene and stream checks all met expectations. `hazard` reports physical detection separately as `seen`, `missed` or null for controls. `intersections` counts target hits inside the simulated 45 m cutoff before signal loss. `returns` counts those retained. `known` counts sectors with positive sampled bounds. `forward_m` is the sampled forward bound. Zero means unknown or blocked. `contact_m` is the conservative horizontal contact distance after allowance and angular expansion. Null means no observed forward contact.

The initial 240-case replay passed 240 expectations. It included 120 observed hazards, 24 deliberate wire misses with zero forward support, and 96 controls. This mix was chosen to test edge cases, so the counts cannot be interpreted as a field detection probability.
