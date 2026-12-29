# Review a hand-launch and belly-landing site

This offline tool compares [the local field plan](FIELD_PLAN.md) with measured terrain and obstacles. It highlights ground sites and projected flight corridors that need inspection and identifies missing survey coverage. It has no connection to the aircraft. It never writes to the station or modifies a mission, a fence or a flight request.

## Create a local report

1. Save a **Hand + belly** station from [Integrated survey](INTEGRATED.md). Keep a copy of the exact QGroundControl mission and fence file selected in the station.
2. Collect the site evidence in a CSV following the format below. Check the horizontal reference, altitude datum, survey date, instrument error and whether each surveyed area includes all relevant objects.
3. Open the field corridor review or run `python corridor_review.py` from the app folder. Choose the saved station JSON, the original mission `.plan`, the survey CSV and a new `.html` file.
4. Open the resulting HTML report locally. Match flagged CSV lines to the survey, inspect the unknown areas on the maps, and revisit each potential conflict. Keep these records private.

The script uses the project's Python dependencies, including Shapely 2. It extracts the numeric field and aircraft limits from a version 2 station and verifies the mission fingerprint. It does not open any equipment, model or bridge paths from the station. A copy of the matching plan can be reviewed on a separate computer. To run without desktop prompts, use the following command.

```sh
python corridor_review.py station.json mission.plan survey.csv review.html
```

The report must be a new file. A successful export means the analysis ran. The tool does not approve flights.

## CSV specification

Use UTF-8, decimal points, commas and this exact header. The three example lines below are invented to illustrate the columns.

```csv
kind,lat,lon,top_amsl_m,radius_m,xy_error_m,z_error_m
terrain,41.00000,2.00000,50.0,0,0.5,0.25
obstacle,41.00180,2.00000,74.5,2.5,1.0,0.5
survey,41.00009,2.00000,50.3,5.0,0.6,0.25
```

| Column | Meaning |
| --- | --- |
| `kind` | Use `terrain` for a bare ground measurement, `obstacle` for an object, or `survey` only for a complete upper bound across an inspected disc. |
| `lat`, `lon` | WGS84 decimal degrees at the centre, latitude first. Use a local survey within 10 km of both launch and touchdown. |
| `top_amsl_m` | Highest measured elevation in metres above mean sea level, using the same datum as the field plan. For an obstacle, add its height above ground to the elevation of the base. |
| `radius_m` | Radius in metres. Use zero for a point sample. For an obstacle, enclose its full horizontal extent. For a survey, the entire disc must have been inspected. |
| `xy_error_m` | Nonnegative horizontal positional uncertainty in metres. Include registration and mapping error. |
| `z_error_m` | Nonnegative vertical uncertainty in metres, including elevation and datum errors. |

A **survey** row asserts an upper elevation bound including all relevant terrain and objects throughout the entire disc. Use it only when the measurement method and site inspection support that claim. A set of point elevations, a bare-earth grid or empty space between returns leaves unknowns. Keep radius zero for isolated samples. For broad discs a single high point can make the entire area appear in conflict. Subdivide only where separate measurements support tighter bounds. Include terrain observations to check low ground and depressions on the landing patch. The input limit is 20,000 rows and 8 MiB.

## Read the report

- **Amber** indicates unknown coverage. Each survey radius loses its horizontal uncertainty before it can count towards coverage. The tool merges overlapping measured areas. Individual obstacles, terrain-only rows and points contribute zero coverage. The table gives an example location inside each remaining gap as local east and north offsets in metres, referenced to launch or touchdown.
- **Teal** marks the declared extent of complete surveys. It can contain high obstacles and does not imply free space.
- **Red dots** mark conflicts. Each measurement is checked with its full radius **plus** horizontal uncertainty and its top elevation **plus** vertical uncertainty. A dot can sit on the footprint boundary when the measurement centre lies outside. The table includes every flag even when dots overlap. Very dense results suppress the map and retain the numerical report.

The two local coordinate systems use the same WGS84 tangent-plane projection as the field planner. The release and climb follow the declared heading through the release distance and then toward Takeoff. Hold entry covers the convex hull from Takeoff to the full survey orbit disc. Recovery includes the full approach orbit disc, the tangent to the independently positioned touchdown point and the oriented patch including its declared slide allowance. Widths include the position and study margins. Areas overlap by design and use separate map scales.

The flight comparison uses a straight height profile through climb or descent, reduced by the flight half-height and site elevation tolerance. The screen checks the lower end of each expanded measurement's projection and allows extra along-track distance for start error and touchdown scatter. The modelled band can meet ground near release and contact. Review those flags individually. On the release and landing surfaces every reported obstacle needs review. Elevated surfaces and terrain measurements extending below the tolerance are flagged as well.

This model cannot measure vegetation, wires, surface firmness, propeller clearance, changing hazards, wind or the actual flight path. It omits arbitrary return transit, go-arounds, flare, PX4 acceptance tolerances and touchdown nudges. Check site suitability, actual PX4 configuration, sensor performance and release and recovery behaviour independently. The offline report is separate from all live checks.

## Regression tests

`python -m unittest -v test_corridor_review` uses invented terrain, objects and flight geometry. It checks incomplete coverage, overlap counting, map and report generation, uncertainty, different release and patch heights, both orbit directions, invalid input and changed plans.
