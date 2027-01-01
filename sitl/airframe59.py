"""Offline screening of unmeasured V-tail pusher profiles. See AIRFRAME59.md."""
import argparse
import hashlib
import json
import math
from pathlib import Path

if __package__:
    from . import parts55, physics55 as physics, review56
else:
    import parts55
    import physics55 as physics
    import review56


PROFILE = Path(__file__).with_suffix('.json')
SCHEMA = 'raptorbench.airframe/1'
RHO_REFERENCE = 1.225
require = physics._require


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


def _positive(value):
    return _number(value) and value > 0


def _labels(items):
    return (type(items) is list and 1 <= len(items) <= 32
            and all(type(i) is dict and type(i.get('name')) is str and i['name'].strip()
                    for i in items) and len({i['name'] for i in items}) == len(items))


def validate(config):
    fields = ('schema description airframes polar tail_chord_m max_thrust_by_tas '
              'motor_input_limit_w pack_current_limit_a tas_mps bank_deg one_way_m '
              'launch_and_landing_wh winds')
    require(type(config) is dict and set(config) == set(fields.split()) and config['schema'] == SCHEMA,
            'Unknown study schema or fields')
    require(type(config['description']) is str and config['description'].strip(), 'Describe the study')
    require(all(_positive(config[k]) for k in ('tail_chord_m', 'motor_input_limit_w',
                                               'pack_current_limit_a', 'one_way_m'))
            and _number(config['bank_deg']) and 0 <= config['bank_deg'] < 90
            and _number(config['launch_and_landing_wh']) and config['launch_and_landing_wh'] >= 0,
            'Invalid geometry, power or mission budget')
    require(all(_labels(config[k]) for k in ('winds', 'airframes', 'polar')),
            'Use 1 to 32 unique names per group')
    for wind in config['winds']:
        require(set(wind) == {'name', 'outbound_tail_mps', 'cross_mps'}
                and _number(wind['outbound_tail_mps']) and _number(wind['cross_mps']),
                'Specify two wind components')
    for entry in config['airframes']:
        require(set(entry) == {'name', 'parts', 'geometry'} and type(entry['parts']) is list
                and len(entry['parts']) == 4 and type(entry['geometry']) is dict
                and all(_number(v) for v in entry['geometry'].values()),
                'Check geometry and part selections')
    for polar in config['polar']:
        require(set(polar) == {'name', 'wing_cl_limit', 'tail_cl_limit', 'wing_body_cd0',
                               'tail_cd0', 'span_efficiency', 'propeller_efficiency'}
                and all(_positive(v) for k, v in polar.items() if k != 'name')
                and max(polar['span_efficiency'], polar['propeller_efficiency']) <= 1,
                'Invalid aerodynamic assumptions')
    curve = config['max_thrust_by_tas']
    require(type(curve) is list and len(curve) >= 2
            and all(type(pair) is list and len(pair) == 2 and all(_number(v) and v >= 0 for v in pair)
                    for pair in curve)
            and all(a[0] < b[0] for a, b in zip(curve, curve[1:])), 'Invalid thrust curve')
    speeds = config['tas_mps']
    require(type(speeds) is list and 1 <= len(speeds) <= 200 and all(_positive(v) for v in speeds)
            and sorted(set(speeds)) == speeds, 'Specify ascending, distinct true airspeeds')
    require(math.prod(len(config[k]) for k in ('winds', 'airframes', 'polar', 'tas_mps')) <= 10000,
            'Use at most 10,000 combinations')


def aircraft(catalog, entry, tail_chord):
    # Reuse the component offsets, loads and pack ageing of the 5.5 worksheet.
    c = dict(catalog, airframe={**catalog['airframe'], **entry['geometry']})
    selection = parts55.compare(c, entry['parts'])
    profile = selection['selected_profile']
    frame = physics.Airframe(**profile['airframe'])
    pack = physics.Battery(**profile['battery'])
    loads = physics.Loads(**profile['loads'])
    twin = physics.describe(frame, profile['payload_kg'], loads.density_kg_m3)
    require(frame.wing_x_m > frame.tail_x_m, 'Tail must be aft of the wing')
    require(frame.prop_hub_x_m < twin['cg_x_m'], 'Pusher hub must be aft of the centre of mass')
    # Ideal pitch moment balance about CG. No separate airfoil or thrust-line moment.
    wing_share = (twin['cg_x_m']-frame.tail_x_m)/(frame.wing_x_m-frame.tail_x_m)
    require(wing_share > 0, 'This model assumes positive wing lift')
    cant = math.cos(math.radians(frame.tail_cant_deg))
    panels = 2*frame.tail_half_span_m/cant  # half span in 5.5 is the horizontal projection
    row = selection['rows'][0]
    return dict(name=entry['name'], parts=entry['parts'], mass_kg=twin['mass_kg'],
                cg_x_m=twin['cg_x_m'], payload_kg=profile['payload_kg'], pack=pack, loads=loads,
                mass_ok=twin['mass_kg'] <= c['study']['mass_ceiling_kg']+1e-10,
                cg_ok=row['checks']['cg'], electronics_w=row['electronics_w'],
                capacity_wh=physics.capacity(pack, profile['cycles'], profile['ambient_c']),
                surfaces={'wing': (wing_share, twin['wing_area_m2'], twin['aspect_ratio']),
                          'tail': ((1-wing_share)/cant, panels*tail_chord, panels/tail_chord)})


def lift_floor(model, polar, bank_deg):
    """Minimum equivalent speed from assumed lift-coefficient ceilings, no margin."""
    normal = model['mass_kg']*physics.G/math.cos(math.radians(bank_deg))
    return max(math.sqrt(2*normal*abs(share)/(RHO_REFERENCE*area*polar[key+'_cl_limit']))
               for key, (share, area, _) in model['surfaces'].items())


def thrust(curve, speed):
    for (x1, y1), (x2, y2) in zip(curve, curve[1:]):
        if x1 <= speed <= x2:
            return y1+(speed-x1)*(y2-y1)/(x2-x1)
    return None


def point(model, config, polar, speed, bank_deg):
    """Constant true airspeed, steady level or coordinated level turn."""
    pack, loads = model['pack'], model['loads']
    normal = model['mass_kg']*physics.G/math.cos(math.radians(bank_deg))
    q = .5*loads.density_kg_m3*speed**2
    drag, cl, issues = 0., {}, []
    for key, (share, area, aspect) in model['surfaces'].items():
        cl[key] = share*normal/(q*area)
        if abs(cl[key]) > polar[key+'_cl_limit']:
            issues.append(key+'_lift')
        parasite = polar['wing_body_cd0'] if key == 'wing' else polar['tail_cd0']
        drag += q*area*(parasite + cl[key]**2/(math.pi*polar['span_efficiency']*aspect))
    available = thrust(config['max_thrust_by_tas'], speed)
    if available is None:
        issues.append('unknown_thrust')
    elif drag > available:
        issues.append('thrust')
    motor = drag*speed/(loads.motor_efficiency*polar['propeller_efficiency'])
    if motor > config['motor_input_limit_w']:
        issues.append('motor_power')
    electrical = model['electronics_w']+motor
    # Lower-current root of P = I(V - IR), with a stable expression even when R = 0.
    disc = pack.nominal_v**2-4*pack.resistance_ohm*electrical
    if disc < 0:
        current = power = None
        issues.append('voltage_sag')
    else:
        current = 2*electrical/(pack.nominal_v+math.sqrt(disc))
        power = current*pack.nominal_v
        if current > config['pack_current_limit_a']:
            issues.append('pack_current')
    return dict(cl=cl, drag_n=drag, available_thrust_n=available, motor_w=motor,
                current_a=current, pack_w=power, issues=issues)


def mission(model, config, wind, speed, straight, turn):
    """Two equal straight legs. The survey segment uses the selected bank throughout."""
    pack = model['pack']
    issues = sorted(set(straight['issues']+turn['issues']))
    if not model['mass_ok']:
        issues.append('mass_ceiling')
    if model['cg_ok'] is False:
        issues.append('cg_window')
    air_sq = speed**2-wind['cross_mps']**2
    along = math.sqrt(max(0., air_sq))
    tail = wind['outbound_tail_mps']
    transit = {}
    if air_sq <= 0:
        issues.append('crosswind')
    else:
        for phase, ground in [('outbound', along+tail), ('return', along-tail)]:
            if ground <= 0:
                issues.append(phase+'_wind')
            else:
                transit[phase+'_s'] = config['one_way_m']/ground
    budget = model['capacity_wh']*(pack.start_fraction-pack.reserve_fraction)-config['launch_and_landing_wh']
    minutes = transit_wh = None
    if not issues:
        transit['outbound_wh'] = transit['outbound_s']*straight['pack_w']/3600
        transit['return_wh'] = transit['return_s']*straight['pack_w']/3600
        transit_wh = transit['outbound_wh']+transit['return_wh']
        remaining = budget-transit_wh
        if remaining <= 0:
            issues.append('energy')
        else:
            minutes = 60*remaining/turn['pack_w']
    return dict(wind=wind['name'], tas_mps=speed, **transit, transit_wh=transit_wh,
                survey_min=minutes, issues=issues)


def compare(config, catalog, evidence, *, details=False):
    validate(config)
    flights = review56.checked(evidence)['follow56d']
    passes = [r for r in flights if r['outcome'] == 'PASS']
    require(passes, 'No passing 5.6 survey-speed records')
    results = []
    for entry in config['airframes']:
        model = aircraft(catalog, entry, config['tail_chord_m'])
        for polar in config['polar']:
            floor = lift_floor(model, polar, 0)
            rows = {w['name']: [] for w in config['winds']}
            points = []
            for speed in config['tas_mps']:
                straight = point(model, config, polar, speed, 0)
                turn = point(model, config, polar, speed, config['bank_deg'])
                points.append(dict(tas_mps=speed, straight=straight, survey=turn))
                for wind in config['winds']:
                    rows[wind['name']].append(mission(model, config, wind, speed, straight, turn))
            data = {k: model[k] for k in ('name', 'parts', 'mass_kg', 'payload_kg', 'cg_x_m',
                                           'mass_ok', 'cg_ok', 'capacity_wh', 'electronics_w')}
            data.update(polar=polar['name'], level_floor_eas_mps=floor,
                        reserve_wh=model['capacity_wh']*model['pack'].reserve_fraction,
                        starting_wh=model['capacity_wh']*model['pack'].start_fraction,
                        turn_floor_eas_mps=lift_floor(model, polar, config['bank_deg']),
                        logged_max_below=sum(r['max_mps'] < floor for r in passes),
                        logged_min_below=sum(r['min_mps'] < floor for r in passes))
            by_wind = []
            for wind, scenarios in rows.items():
                usable = [r for r in scenarios if r['survey_min'] is not None]
                by_wind.append(dict(wind=wind, within_assumptions=len(usable),
                                    longest_survey_min=max((r['survey_min'] for r in usable), default=None),
                                    issues=sorted({i for r in scenarios for i in r['issues']})))
            data.update(by_wind=by_wind)
            if details:
                data.update(points=points, missions=rows)
            results.append(data)
    return physics._plain(dict(schema=SCHEMA, scope='Unmeasured sensitivity study only',
                               inputs_sha256={k: hashlib.sha256(json.dumps(v, sort_keys=True,
                                   allow_nan=False).encode()).hexdigest() for k,v in
                                   [('profile',config), ('parts',catalog), ('audit',evidence)]},
                               survey_speed_records=len(passes), rows=results))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=PROFILE)
    parser.add_argument('--catalog', type=Path, default=parts55.CATALOG)
    parser.add_argument('--details', action='store_true', help='Include every speed and excluded combination')
    args = parser.parse_args()
    try:
        report = compare(review56.read(args.profile), review56.read(args.catalog),
                         review56.read(review56.ARCHIVE), details=args.details)
    except (ValueError, KeyError, TypeError, OSError, ArithmeticError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
