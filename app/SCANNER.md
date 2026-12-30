> **5.1 experimental** · See [Integrated survey](INTEGRATED.md) and [local avoidance](AVOIDANCE.md) for the aircraft controller. The older 4.5 panels remain separate.

## Review a recorded environment

1. In **Analysis → Environment review**, choose **guidance.jsonl** from a finished integrated camera session. The PX4 simulator's **sortie.jsonl** also works.
2. Optionally add an independently measured terrain reference using the format below. Skip this step if the coordinate frames differ or heights are unknown.
3. Open the local report. The red bars show how often the scanner fell short of the planning distance by direction relative to the nose. A zero return gives no clearance. Check the indicated sample count and gaps between logged sweeps.
4. Choose north up or a side view and select a measured cell to see the range of recorded elevations. Compare the height, repeated observations and terrain layers. Orange cells contain tagged returns. Keep these records private along with their corresponding plan and calibration.

Run the same [review tool](environment_review.py) from the app folder. Both flags are optional. The output folder must be new.

```sh
python3 environment_review.py /path/to/guidance.jsonl --terrain /path/to/terrain.csv --output /path/to/new_review
```

### Data and limits

The optional terrain CSV header is `east_m,north_m,terrain_amsl_m`. Use one independently established elevation per 2 m by 2 m tile, in the same east and north reference frame as the logged aircraft poses and the same vertical datum. Tile edges are even multiples of two metres and each tile includes its lower coordinate boundaries. Unsurveyed tiles stay unknown. The displayed terrain difference subtracts the reference from the highest selected return in that 3D cell. This local format differs from the geodetic survey used for [launch and recovery review](CORRIDOR_REVIEW.md).

| File | Contents |
| --- | --- |
| environment.html | Interactive portable report. No external servers, maps or scripts |
| coverage.csv | Sweep index, aircraft position, number of sampled directions, nearest horizontal bound and sectors supported to the planning distance |
| cells.csv | Occupied 2 m by 2 m by 1 m cells, centre, counts, sweep indices, observed height extrema and optional terrain comparison |
| cells.ply | Local XYZ cell centres with sample and tag counts for 3D point viewers. Omitted for an empty map |

Version 5.0 stores up to 216 samples in each guidance record. Each of 72 sectors contributes at most one nearest slant return below, inside and above the protected band, subject to the configured slant range. Tagged measurements remain visible. Distances are quantised in centimetres for storage. The nearest horizontal bound in the coverage log uses all valid returns and can exceed the mapping limit. Older recordings lack these directional profiles and show aggregate coverage only.

The report includes preview as well as active guidance rows. Unsent and dropped frames may leave no evidence. The map uses the sweep attitude and a first-order translation to the estimated sweep midpoint. It cannot compensate individual beam motion, calibration errors, occlusions or moving surfaces. A single object can fill several cells and a single cell can contain several objects. A low echo can come from grass or foliage. This output cannot establish terrain clearance or identify obstacle types. Keep original scanner data separately for validation.

Each review accepts a single log up to 512 MiB, 100,000 logged sweeps, 64 KiB per record and 100,000 measured cells. A terrain file can contain up to 100,000 references within 16 MB. Check storage and processing latency with both sensors enabled.

# Raptor Bench 4.5 · Obstacle scanners

**Purchase decision.** Hold off on buying an airborne scanner. The Livox Mid-360L is a candidate for ground testing if you can borrow one. Power, space, mounting, balance and coverage on the proposed V-tail have not been established. Keep propulsion disconnected for development. The optional PX4 interface can issue real commands.

## What you can do

| Task | Where to go | What changes |
| --- | --- | --- |
| Check a candidate without hardware | Area search → Build route, then enter the four limits in Scanner diversions and open Scanner check | Compares the entered range with each planned survey leg. No connection is needed. |
| Inspect a real point cloud | Scanner check → Open live Livox monitor | Shows the nearest horizontal return and 72 sectors. Grey marks indicate missing directions. Outlying points beyond 45 m are outside the chart. The monitor has no PX4 access. |
| Plan around a fixed obstruction | Live monitor → Map a fixed obstacle from the ground | Saves an extra no-fly circle in a new fence template. Build a route from that template to avoid the exclusion. |
| Block a proposed manoeuvre | Scanner check → Use Livox to block diversions | Requires a second, independent primary scan in Scanner diversions. Can narrow a proposed route or cancel an automatic request. |
| Find and film birds | Area search → Find birds | Records camera sightings. The detector has no input to the route, controls or scanner. |

## Comparing sensors

The [Mid-360L data sheet](https://www.livoxtech.com/mid-360l/specs) lists 245 g, 65 × 65 × 63 mm, 4.2 W, 12–27 V DC and 100 BASE-TX Ethernet. The head alone is about 8.2% of a hypothetical 3 kg takeoff mass. That percentage says nothing about spare payload. Include cables, mount, converter, computer, flight hardware, cameras and battery in the weighed configuration. Verify power headroom, centre of gravity, vibration, cooling and unobstructed view around the airframe. A rear propeller, tail, wing or mount can block beams or appear as close obstacles.

The typical figure is 45 m at 10% reflectivity under 100 klx. The 100 m cutoff is a processing limit. The manufacturer quotes range precision of ≤3 cm at one standard deviation at 10 m on an 80% reflective target at 25 °C. That statistic does not describe the probability of seeing a dark branch. Horizontal coverage spans 360° and vertical coverage typically extends 10° down to 34° up. Bank and pitch rotate that band. This sensor cannot see through obstacles, around the airframe or in all directions above and below it.

[MYBOTSHOP](https://www.mybotshop.de/Livox-Mid360L_1) listed €399.95 including 19% VAT before shipping, with manufacturer delivery unconfirmed. [Unitree](https://www.unitree.com/L2/) lists the L1 PM at US$249 with 10 m at 10% reflectivity, the L1 RM at US$309 with 15 m, and the L2 at US$419 with 15 m. These are comparison prices in different currencies. None meets the example route's range requirement. The Unitree devices use a different interface and are not integrated.

## Range before price

In the app, **Usable range** starts at 45 m for comparison. Replace it with a measured conservative range on representative obstacles. It never sets the flight controller or the range advertised by the primary scanner. At approval, the app independently checks the primary scanner’s reported range. It refuses approval when all nominal legs fail. An advertised maximum can still exceed the true usable range.

The current algorithm needs to observe the shortcut, the rejoin turn and the full next leg from the same location. It also needs space for the next turn. Its first check requires the trigger distance to exceed ground speed limit × total response time + tested turn radius + clearance margin. Primary range must exceed trigger + margin. The geometric check can require substantially more.

In the fictional regression test, 20 m/s × 0.4 s + 18 m = 26 m of response allowance. With an 8 m margin, the trigger must exceed 34 m. The test uses a 130 m trigger so range must exceed 138 m even before the geometry check. The lowest nominal geometric bound is about 213.26 m. At 45 m, zero of 13 nominal legs pass. At a fictional 450 m, six pass the range screen alone. Lowering only the trigger to 36 m still gives zero at 45 m. These figures are specific to the test. Do not copy its limits into an aircraft profile.

The offline check considers positions on nominal straight lines, allows heading deviation and gives the scanner the benefit of ideal visibility. It counts even the terminal legs that have too few later points. A leg above the lower bound may still have no feasible turn. Off-course positions, wind, obstruction by other objects, pose error and dynamics require separate tests.

## Connect a sensor on a workbench

1. Confirm with the supplier that the exact **L** variant and firmware work with the available [Livox SDK2 and ROS Driver 2](https://github.com/Livox-SDK/livox_ros_driver2) versions. Check the [manufacturer manual and downloads](https://www.livoxtech.com/mid-360l/downloads) for power and Ethernet installation. The public driver documentation names Mid-360. The specific L combination has not been verified here.
2. On the computer attached to the sensor, start an isolated local ROS 2 driver configured for one device, 10 Hz, native untransformed coordinates and `xfer_format=1`. Source ROS and the driver's workspace in the shell where you launch the monitor. The app expects `livox_ros_driver2/msg/CustomMsg`. It cannot read a generic PointCloud2 topic, a raw Ethernet socket or a serial LiDAR. The desktop installer does not install ROS or the vendor driver.
3. Use the same Python version as ROS, with Tk, NumPy and the packages in requirements-bench.txt. From the extracted app directory, a compatible ROS shell can check imports and open the monitor directly. An isolated desktop environment may hide ROS. Use a matching Python environment with access to ROS system packages.

```sh
python3 -c "import tkinter, numpy, rclpy, livox_ros_driver2.msg"
python3 livox_panel.py
```

4. Use the driver's absolute topic, exact frame name and numeric lidar_id from a message. The ID is a driver handle byte, separate from the PX4 system ID. Enter a bench warning distance and press **Connect to scanner**. With the scanner stationary and aligned, use inert targets at measured positions to verify front, left, right, back and distance. The display projects horizontally and includes returns at every height. Check for false positives from the installation and ground. Removing obstructions does not prove that no hazards are present.
5. The monitor needs two fresh clouds, monotonic sensor offsets, matching header and timebase, a single local publisher and usable DDS timestamps. It rejects a detected simulated clock. Clock resets, changed identity and malformed messages can require reconnecting. A ROS topic, frame and ID do not authenticate the device. Source identity checks depend on middleware metadata. No optical acquisition time, actual device identity or calibration is independently verified.

## Map a fixed obstruction before a survey

Use a level, stationary ground scanner at a surveyed position, with +X forward, +Y left and +Z up. Start the monitor, then choose **Map a fixed obstacle from the ground**. Choose a QGroundControl PX4 fixed-wing fence template with a planned home and no mission items. Enter the sensor latitude, longitude and forward direction clockwise from true north. Coordinates stay on that computer.

The minimum height is relative to the scanner. An object below this cutoff is omitted. Enter extra radius for position, orientation and measurement errors and the unseen side of the obstruction. The app freezes a single fresh scan and places **all** nonzero returns at or above the chosen height inside one horizontal circle, including tagged points. Unrelated points can make the circle too broad. A single scan will miss hidden surfaces. Inspect the site and proposed extent independently. Use a new scan or a surveyed exclusion in QGroundControl if the result is unsuitable.

Review the centre and radius. Save a **new** template, then open it in **Build route**. The planner routes around the added circle and the usual clearance margin or reports failure. The template is empty of flight commands. Inspect the final mission, fence, terrain, wind, actual turns, takeoff and recovery independently. This workflow does not map a moving aircraft or update an active mission.

## What can happen during a diversion

See [AREA_SEARCH.md](AREA_SEARCH.md) for the dedicated primary MAVLink volume scan and authorization process. Basic live avoidance requires that independent source and a pilot. The prototype can only select a later approved survey item. The Livox monitor by itself cannot request a turn. Closing it does not stop the separate survey session.

To test a second sensor, fill in the Livox fields and tick **Use Livox to block diversions** before connecting tab 3. Use aligned, level, independently calibrated input. The optional veto radius must exceed the response allowance plus clearance and stay within 45 m. Time skew can disqualify even this setting. The optional input is off on launch.

- A return within the veto radius, including a tagged return, blocks automatic requests. Entirely empty or entirely tagged clouds cannot pass. Individual empty sectors stay unknown. They never replace primary data. A change to the frame at final transmission cancels a request.
- A farther contact trims the independently measured primary sweep. It limits space behind the hit and adjacent bearings. The implementation uses the nearest horizontal projection per five-degree sector, a 15° half-width including bin overlap, and a range deduction for sweep span and receipt skew at the ground speed limit. These modelling allowances are unvalidated. Include residual pose and mounting errors in the tested margin. Livox data can remove alternate choices. It cannot initiate a diversion, add measured range or restore a missing primary sector.
- The additional interlock checks 75–125 ms cloud spans, a maximum uncovered interval of 25 ms between consecutive acquisitions while authorized, scanner alignment within 220 ms and age including measured DDS delay and sweep span within 350 ms or the shorter response setting. Sequence gaps, when reported, and missed local updates revoke approval. These checks cannot identify all upstream losses or delays.
- **A stop or fault blocks future requests only.** It cannot cancel a sent command or stop the aircraft. A pilot must be able to take over independently. The system cannot reliably avoid wires, moving traffic, terrain or unexpected obstacles in a turn. There is no autonomous pursuit.

## What is still needed

Obtain the measured payload and balance allowance, mounted sensor coverage, worst-case detectable range, power and latency, worst-case ground speed, demonstrated turn radius, wind and tracking error for this airframe. Test exact driver output, PX4 mission handling, control handover and sensor faults with hardware and propulsion disconnected. Validate the real flight envelope separately with qualified supervision. The included automated checks use synthetic messages, geometry and serial peers. They provide no field or firmware validation.

[PX4 fixed-wing mission](https://docs.px4.io/v1.17/en/flight_modes_fw/mission) · [PX4 collision prevention](https://docs.px4.io/v1.17/en/computer_vision/collision_prevention)
