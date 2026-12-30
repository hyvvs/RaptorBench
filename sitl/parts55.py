"""Offline comparison of V-tail pusher payload combinations. No aircraft I/O."""
import argparse
from dataclasses import asdict, replace
from html import escape
from itertools import product
import json
import math
from pathlib import Path

if __package__:
    from . import physics55 as p
else:
    import physics55 as p


CATALOG = Path(__file__).with_suffix('.json')
GROUPS = ('battery', 'camera', 'lidar', 'computer')
COLUMNS = dict(battery={'pack'}, camera={'watts'}, lidar={'watts'}, computer={'base_w', 'inference_w'})
SCOPE = 'Provisional level-flight scenarios. The numbers are estimates, with no measured flight limits.'


def _number(x):
    return type(x) in (float, int) and math.isfinite(x)


def _label(s):
    return type(s) is str and s.strip() and s.strip() == s


def _validate(c):
    check = p._require
    check(set(c) == {*GROUPS, 'study', 'airframe', 'loads', 'description', 'aerodynamics'}
          and _label(c['description']), 'Check catalogue fields and description')
    s = c['study']
    check(set(s) == {'mass_ceiling_kg', 'cg_window_m', 'price_ceiling', 'currency', 'ambient_c',
                     'cycles', 'servo_activity_fraction', 'launch_and_recovery_wh',
                     'usable_footage_fraction'}, 'Check study fields')
    for key in ('mass_ceiling_kg', 'ambient_c', 'launch_and_recovery_wh', 'servo_activity_fraction',
                'usable_footage_fraction'):
        check(_number(s[key]), f'Invalid {key}')
    check(s['mass_ceiling_kg'] > 0 and s['launch_and_recovery_wh'] >= 0 and
          0 <= s['servo_activity_fraction'] <= 1 and 0 <= s['usable_footage_fraction'] <= 1,
          'Check mass, energy and activity fractions')
    window, limit = s['cg_window_m'], s['price_ceiling']
    check(window is None or (isinstance(window, list) and len(window) == 2 and
          all(_number(v) for v in window) and window[0] <= window[1]), 'Invalid CG window')
    check(limit is None or (_number(limit) and limit >= 0), 'Invalid price ceiling')
    check(s['currency'] is None or _label(s['currency']), 'Invalid currency')
    cases = c['aerodynamics']
    check(1 <= len(cases) <= 16 and len({v['name'] for v in cases}) == len(cases),
          'Use 1 to 16 distinct aerodynamic cases')
    for a in cases:
        check(set(a) == {'name', 'lift_coefficient', 'lift_to_drag'} and _label(a['name'])
              and all(_number(a[k]) and a[k] > 0 for k in ('lift_coefficient', 'lift_to_drag')),
              'Use positive lift and lift-to-drag assumptions')
    check(math.prod(len(c[g]) for g in GROUPS) in range(1, 4097), 'Use 1 to 4096 combinations')
    for group in GROUPS:
        check(len({row['id'] for row in c[group]}) == len(c[group]), f'Duplicate ID in {group}')
        for row in c[group]:
            check(set(row) == {'id', 'x_m', 'mass_kg', 'price'} | COLUMNS[group] and _label(row['id'])
                  and _number(row['mass_kg']) and row['mass_kg'] > 0 and _number(row['x_m']),
                  f'Check fields, mass and mount for {group}')
            price = row['price']
            check(price is None or (_number(price) and price >= 0), 'Invalid price')
            if price is not None or limit is not None:
                check(_label(s['currency']), 'Specify one currency for entered prices')
            if group == 'battery':
                check({'nominal_wh', 'nominal_v'} <= set(row['pack']), 'Specify pack Wh and volts')
            else:
                check(all(_number(row[k]) and row[k] >= 0 for k in COLUMNS[group]), 'Invalid power')
    check(not {'battery_kg', 'battery_x_m', 'camera_x_m', 'lidar_x_m', 'computer_x_m',
               'camera_fraction', 'lidar_fraction', 'computer_fraction'}.intersection(c['airframe'])
          and not {'cameras_w', 'lidar_w', 'computer_base_w', 'inference_w'}.intersection(c['loads']),
          'Specify component inputs only in their corresponding groups')


def _combination(c, battery, camera, lidar, computer):
    items = (battery, camera, lidar, computer)
    s = c['study']
    payload = sum(item['mass_kg'] for item in items[1:])
    frame = replace(p.Airframe(**c['airframe']), battery_kg=battery['mass_kg'], battery_x_m=battery['x_m'],
                    camera_fraction=camera['mass_kg']/payload, camera_x_m=camera['x_m'],
                    lidar_fraction=lidar['mass_kg']/payload, lidar_x_m=lidar['x_m'],
                    computer_fraction=computer['mass_kg']/payload, computer_x_m=computer['x_m'])
    loads = replace(p.Loads(**c['loads']), cameras_w=camera['watts'], lidar_w=lidar['watts'],
                    computer_base_w=computer['base_w'], inference_w=computer['inference_w'])
    pack = p.Battery(**battery['pack'])
    p._check_profile(frame, pack, loads, payload, s['ambient_c'], s['cycles'])
    twin = p.describe(frame, payload, loads.density_kg_m3)
    capacity = p.capacity(pack, s['cycles'], s['ambient_c'])
    budget = capacity*(pack.start_fraction-pack.reserve_fraction)-s['launch_and_recovery_wh']
    fixed = (loads.controller_w + loads.computer_base_w + loads.inference_w + loads.cameras_w +
             loads.lidar_w + loads.navigation_radio_w + loads.storage_w + loads.servos_idle_w +
             s['servo_activity_fraction']*loads.servos_dynamic_w)
    weight = twin['mass_kg']*p.G
    scenarios = []
    for case in c['aerodynamics']:
        # A hypothetical level-flight point with lift equal to weight, thrust equal to drag.
        speed = math.sqrt(2*twin['wing_loading_n_m2']/(loads.density_kg_m3*case['lift_coefficient']))
        motor = weight*speed/(case['lift_to_drag']*loads.motor_efficiency)
        loss = pack.resistance_ohm*((motor+fixed)/pack.nominal_v)**2
        total = motor+fixed+loss
        minutes = 60*max(0., budget)/total
        scenarios.append(dict(name=case['name'], lift_speed_mps=speed, propulsion_w=motor,
                              battery_loss_w=loss, total_w=total, survey_min=minutes,
                              usable_min=minutes*s['usable_footage_fraction']))
    prices = [v['price'] for v in items]
    cost = sum(prices) if None not in prices else None
    cg = twin['cg_x_m']
    window, limit = s['cg_window_m'], s['price_ceiling']
    checks = dict(mass=twin['mass_kg'] <= s['mass_ceiling_kg']+1e-10, energy=budget > 0,
                  cg=None if window is None else window[0] <= cg <= window[1],
                  price=None if cost is None or limit is None else cost <= limit)
    row = dict(ids=[item['id'] for item in items], payload_kg=payload, mass_kg=twin['mass_kg'],
               margin_kg=s['mass_ceiling_kg']-twin['mass_kg'], cg_x_m=cg, parts_price=cost,
               wing_loading_n_m2=twin['wing_loading_n_m2'],
               required_cl_15mps=twin['required_lift_coefficient_at_15mps'], capacity_wh=capacity,
               survey_budget_wh=budget, electronics_w=fixed, checks=checks, cases=scenarios)
    profile = dict(airframe=asdict(frame), loads=asdict(loads), battery=asdict(pack),
                   payload_kg=payload, ambient_c=s['ambient_c'], cycles=s['cycles'])
    return row, profile


def compare(catalog, select=None):
    """Enumerate all combinations or choose IDs in battery, camera, lidar, computer order."""
    _validate(catalog)
    rows, selected = [], None
    for items in product(*(catalog[group] for group in GROUPS)):
        if select is not None and list(select) != [item['id'] for item in items]:
            continue
        row, profile = _combination(catalog, *items)
        rows.append(row)
        if select is not None:
            selected = profile
    p._require(rows, 'No matching selection. Check battery, camera, lidar, computer IDs in that order')
    rows.sort(key=lambda r: (False in r['checks'].values(), r['parts_price'] is None,
                             r['parts_price'] or 0, r['mass_kg']))
    # Keep full precision in the profile so component fractions still sum to one.
    return dict(scope=SCOPE, catalog=catalog, rows=p._plain(rows), selected_profile=selected)


def html(report):
    """A portable, filterable table. All user-entered labels remain literal text."""
    c = report['catalog']
    s = c['study']
    a = p.Airframe(**c['airframe'])
    controls = []
    for group in GROUPS:
        options = ''.join('<option>'+escape(i['id'])+'</option>' for i in c[group])
        controls.append(f'<label>{group.title()} <select><option value="">All</option>{options}</select></label>')
    body = []
    for r in report['rows']:
        ids = ''.join('<td>'+escape(i)+'</td>' for i in r['ids'])
        failed = [k.upper() for k, v in r['checks'].items() if v is False]
        notes = 'Outside ' + ', '.join(failed) if failed else '—'
        if r['checks']['cg'] is None:
            notes += ' · CG untested'
        if s['price_ceiling'] is not None and r['parts_price'] is None:
            notes += ' · price unknown'
        cost = '—' if r['parts_price'] is None else f"{r['parts_price']:.2f}"
        for case in r['cases']:
            body.append(f"""<tr>{ids}<td>{cost}</td><td>{r['payload_kg']:.3f}</td>
              <td>{r['mass_kg']:.3f}</td><td>{r['cg_x_m']*1000:+.1f}</td>
              <td>{r['required_cl_15mps']:.2f}</td><td>{escape(case['name'])}</td>
              <td>{case['lift_speed_mps']:.1f}</td><td>{case['total_w']:.0f}</td>
              <td>{case['survey_min']:.1f}</td><td>{case['usable_min']:.1f}</td>
              <td class="{'fail' if failed else ''}">{notes}</td></tr>""")
    cases = ' · '.join(f"{escape(v['name'])} assumes CL {v['lift_coefficient']:g} and L/D {v['lift_to_drag']:g}"
                       for v in c['aerodynamics'])
    return f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Compare payloads</title>
<style>body{{font:16px system-ui;margin:2.5%;color:#18393d;background:#f5f8f6}}
select,label{{font:inherit;margin:0 12px 8px 0}}div{{max-height:68vh;overflow:auto}}
table{{width:100%;border-spacing:0;font-size:14px;background:white}}
th,td{{padding:.72em;text-align:right;border-bottom:1px solid #d6dfdb}}
th{{position:sticky;top:0;background:#164449;color:white}}.fail{{color:#9e3529;font-weight:bold}}
tr:hover{{background:#e2eee9}}</style><h1>Compare payloads</h1>
<p>{escape(c['description'])} {SCOPE}</p>
<p>{a.span_m:g} m span · {a.length_m:g} m length · {s['mass_ceiling_kg']:g} kg study ceiling ·
{s['launch_and_recovery_wh']:g} Wh set aside for launch and recovery ·
{s['usable_footage_fraction']:.0%} of survey time counted as usable footage</p>
<p>{cases}. Lift speed is the speed required at the assumed lift coefficient.
CG is measured forward from the empty aircraft centre. Prices cover only the four selected parts.</p>
{''.join(controls)}<div><table><thead><tr>
<th>Battery</th><th>Camera</th><th>Lidar</th><th>Computer</th><th>Cost {escape(s['currency'] or '')}</th>
<th>Payload kg</th><th>Total kg</th><th>CG mm</th><th>CL at 15 m/s</th><th>Case</th>
<th>Lift speed m/s</th><th>Power W</th><th>Survey min</th><th>Usable min</th><th>Study checks</th>
</tr></thead><tbody>{''.join(body)}</tbody></table></div>
<script>
const fields = [...document.querySelectorAll("select")];
function filter() {{
  for (const row of document.querySelectorAll("tbody tr"))
    row.hidden = fields.some((s, i) => s.value && row.cells[i].textContent !== s.value);
}}
fields.forEach(s => s.addEventListener("change", filter));
</script></html>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog', type=Path, default=CATALOG)
    parser.add_argument('--select', nargs=4, metavar=tuple(k.upper() for k in GROUPS))
    parser.add_argument('--profile-out', type=Path, help='Write a single physics55 replay profile')
    parser.add_argument('--html', type=Path, help='Write a standalone comparison page')
    args = parser.parse_args()
    if args.profile_out and not args.select:
        parser.error('--profile-out requires --select')
    paths = [path.resolve() for path in (args.catalog, args.profile_out, args.html) if path]
    if len(set(paths)) != len(paths):
        parser.error('Choose separate catalogue and output files')
    try:
        report = compare(json.loads(args.catalog.read_text(encoding='utf-8')), args.select)
        if args.html:
            args.html.write_text(html(report), encoding='utf-8')
        if args.profile_out:
            args.profile_out.write_text(json.dumps(report['selected_profile'], indent=2)+'\n', encoding='utf-8')
        print(json.dumps(report, indent=2, allow_nan=False))
    except (ValueError, KeyError, TypeError, OSError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
