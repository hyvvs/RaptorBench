# Study area

Use **Study area…** in the desktop launcher to inspect a local horizontal fence. This window does not need a route, bird model or camera. It sends no flight commands. You can preview a plan without connecting anything. The separate **Live PX4 survey…** panel can send flight commands and still uses a previously loaded mission.

## Draw the boundary

1. In QGroundControl, open **Plan View → Fence**. Draw one fixed **inclusion** circle or polygon around the permitted area. Use **exclusion** circles or polygons for internal areas you want to keep out of the survey.
2. Save the plan locally as a `.plan` file. No coordinates need to be sent to a chat or Raptor Bench server. QGroundControl's online map providers may receive map tile requests. For sensitive locations, use offline maps.
3. In Raptor Bench choose **Study area… → Open QGroundControl plan…**. Check the scale and outline. Green marks the study area, orange marks exclusions and a blue dot shows an available live position. The local drawing has no satellite imagery. The outline shows the selected boundary without the extra margin.

**Saving a file does not install a fence.** Manage the onboard fence and breach action in QGroundControl. Check all mission and rally point data before any upload, since a plan transfer can replace them as well. This program never writes a fence or changes the breach action.

## Compare a disarmed controller

Use a dedicated local serial link to one PX4 fixed wing with propulsion disconnected. Close other tools using that port. Select the known system ID and your own **Boundary margin (m)**. This is a horizontal buffer for checking position. It is separate from the two bird distances and the camera warning threshold. No flight-specific default is supplied.

**Compare with PX4** reads the actual onboard fence and its configured breach action. It checks all supported geometry, including the distinction between inclusion and exclusion. A missing, unsupported or different fence fails comparison. The app declines a match for disabled, warning-only, termination or unrecognized actions. A match for Hold, Return or Land describes the setting found. It does not certify that the response is suitable. The geofence can be crossed before the aircraft responds.

While connected the panel displays reported position relative to the closest inclusion or exclusion edge. Missing or stale position, GPS health problems, missing geofence health indications or a controller time reset produce an unknown state. A reported fence breach blocks authorization until the link is re-established and verified. The horizontal calculation does not account for altitude, terrain, wind, navigation error, bank, turn radius, sensor delay or the space needed for a recovery path. It cannot detect all excursions between position messages. The margin is an app setting and does not change the onboard fence.

The comparison is a snapshot. Disconnect and compare again after any changes or restart. The app reads coordinates into memory to show the preview. It does not save a new GPS track. Keep plan files and aircraft logs private.

## Required checks for Mission and speed requests

The area tool and the survey panel need exclusive serial access. Disconnect one before using the other. In **Live PX4 survey…** choose the same `.plan` under **Study area** and enter **Area margin (m)**. Keep the camera and obstacle checks configured separately.

- The survey reads waypoints from PX4. It only uses the fence portion of the selected file. It checks the starting location and each horizontal line between navigation points, including crossings of concave edges and exclusion zones.
- It compares the fence and breach action during disarmed review and during the pilot-requested ground recheck. Changes to the file, the stored route, or the supported action invalidate the earlier review.
- A boundary conflict, unknown position or entry into the selected margin inhibits new Mission and automatic speed requests. It invalidates existing speed approval even if position subsequently recovers. Pilot-requested Return remains independent and follows the aircraft's configuration. No recovery path is verified by this check.
- Neither gate turns, stops or diverts a moving aircraft. The previous mode and speed can persist. The stereo warning also cannot certify an unobstructed turn. There is no automatic turn after a bird or obstacle detour.
- The previous `.json` map format is limited to recording and review. It cannot authorize Mission or speed requests. It checks only the mapped straight segments against exclusion circles. It does not supply the study boundary or activate the onboard fence comparison.

## Offline sampling lines

Choose **Map & aircraft → Survey lines**. Open a local .plan, set a row spacing and a horizontal map margin in metres, choose E–W or N–S and click **Draw**. Each blue segment is an independent observation sample. The tool clips the lines inside the outer boundary and splits them around exclusions. It checks each complete segment against the original geometry after conversion back to latitude and longitude. **Save GIS layer…** writes a new GeoJSON of separate lines. This file contains location data. It cannot be uploaded as a flight mission.

The local, north-up grid is centred within the remaining extent. The margin is a map input and has no relationship to bird distance. Curved offsets use short segments and a small extra numerical allowance. The tool does not include connecting turns, terrain, wind, altitude, live obstacles, camera footprint or route feasibility. A very short line can be unusable in flight. Date-line crossing lines can be viewed but require a split study area to export. The map limits sampling to 500 rows and 1,000 separate segments.

## Supported inputs

The reader accepts QGroundControl Plan v1 with geoFence v2 fixed circles or simple polygons v1. Use one inclusion and separate non-overlapping exclusions strictly inside it. Avoid repeated closing vertices, self-intersections, dynamic home-centred fences, nested exclusions and extra fence fields. Maximum 256 coordinates and 1 MiB. The local projection supports latitudes within ±80° and points within 10 km of the first inclusion coordinate. Geometric comparison allows one unit of MAVLink coordinate rounding and 1 cm of radius difference. Airspace altitude limits and additional PX4 restrictions require independent review.

Only software tests have run. These include synthetic positions and an in-memory MAVLink peer. The desktop layout, real firmware, onboard configuration and aircraft response have not been validated.

## References

[PX4 geofence](https://docs.px4.io/main/en/flying/geofence) · [QGroundControl plan format](https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/file_formats/plan.html) · [PX4 safety settings](https://docs.px4.io/main/en/config/safety) · [PX4 GF_ACTION](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#GF_ACTION)
