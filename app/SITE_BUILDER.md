# Build a hand-launch and belly-landing plan

This desktop tool creates a new local QGroundControl mission from the existing geofence and measured site geometry. It calculates the departure and recovery items. [Integrated survey](INTEGRATED.md) chooses the survey route separately while airborne.

## Using the builder

1. Open **Integrated survey → Hand launch → Build hand-launch plan…**. The editor starts with the current fence, tested limits and hand-launch settings. You can also launch **site_builder.py** directly.
2. Choose a QGroundControl **.plan** with one convex inclusion polygon or circle. The builder copies only the fence. Existing mission items remain in the original file. A site with exclusions or competing rally points cannot be used in this workflow.
3. Enter the surveyed positions. All bearings use true north and all elevations use metres above mean sea level (AMSL). Fill in **Tested limits** and **Hand + belly** using [the field measurements guide](FIELD_PLAN.md). The editor supplies no aircraft-specific limits.
4. Choose **Preview and check**. Inspect the north-up diagram and compare the reported final heading, tangent length and slope with the surveyed approach. The blue line is the launch axis. The orange line is the tangent into the landing patch. The return route varies with the end of the survey.
5. Choose **Save new plan…** and a fresh filename. Saving from the integrated panel selects the new file and reviewed measurements in Pilot mode, with approvals cleared. Save an updated local station to retain this selection for the next visit.
6. Review and upload the new plan and fence separately in QGroundControl. Confirm the five items, heights, orbit directions and empty rally set. Verify the actual uploaded mission, fence and parameters through the connected checks before flight. Local checks cannot establish clearance, surface suitability, wind or flight performance.

**Save measurements as…** stores the survey, profile data and optional terrain-relative glide selection in a new private JSON file. It contains precise site coordinates. **Open measurements or limits…** accepts the full file or just the tested limits exported by Integrated survey. Older measurement files default to flare-only terrain use.

The [terrain-relative glide option](FIELD_PLAN.md) changes the settings Raptor Bench checks on the controller. It leaves the mission geometry and planned touchdown point unchanged. The separate [PX4 simulator build](../px4/README.md#terrain-relative-final) includes an experimental correction for descent lag.

## Which measurements determine the mission?

| Measurement | How the builder uses it |
| --- | --- |
| Release latitude, longitude and elevation | Planned home and reference elevation for all relative mission heights |
| Throw bearing and distance from release to hold centre | Direction and length of the surveyed departure axis |
| Signed hold radius | Survey hold size and direction. Positive is clockwise and negative is counterclockwise. |
| Touchdown latitude, longitude and patch elevation | Contact location and recovery elevation independent of release |
| Final bearing and tangent length | Travel direction and straight distance from the orbit exit to contact |
| Signed landing radius | Offset of the orbit centre to the right of final for clockwise travel or left for counterclockwise |
| Orbit exit elevation | Approach height used for the descent and slope checks |

The builder places Takeoff midway between the earliest point allowed by climb performance and the latest point allowed by the near edge of the hold and response distance. It solves the orbit geometry in a local WGS84 tangent plane. The exported mission contains Takeoff, Loiter Unlimited, Land Start, Loiter to Altitude and Land in that order. The survey elevation comes from the tested limits.

The [field validator](field_plan.py) checks the encoded mission before preview and again before publication. Changing the fence source invalidates the preview. The controller's onboard settings can impose larger margins or tighter approach limits than a local preview can check.

## Offline command line

Run from the app directory. The first command opens the form. The other two commands preview and export using a previously saved measurement file.

```sh
python3 site_builder.py
python3 site_builder.py --fence study.plan --measurements surveyed.json
python3 site_builder.py --fence study.plan --measurements surveyed.json --output field.plan
```

Run `python3 -m unittest test_site_builder test_field_plan test_integrated_ui` for the synthetic geometry, encoded MAVLink readback and interface checks. These tests use no actual PX4 connection.
