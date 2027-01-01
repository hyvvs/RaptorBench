"""Small survey aggregates retained before the compact SIH run removes logs."""
import math


def profile(rows):
    if not rows:
        raise ValueError('No active samples')
    elapsed = limited = capped = lag_area = 0.
    alt0 = rows[0]['pose']['alt']
    minimum = alt0
    last = None
    watchdog = []
    for row in rows:
        t = row['sent_s']
        ask, p, f = row['command'], row['pose'], row['feedback']
        values = t, ask['eas'], p['eas'], p['alt']
        if not all(math.isfinite(x) for x in values):
            raise ValueError('Bad request evidence')
        minimum = min(minimum, p['alt'])
        if last is not None:
            dt = t-last['sent_s']
            if not 0 < dt < .25:
                raise ValueError('Unmeasured request interval')
            if ask['state'] == last['command']['state'] == 'FOLLOW':
                elapsed += dt
                prior = last['feedback']
                limited += dt * bool(f.get('response_limited') and prior.get('response_limited'))
                capped += dt * (f.get('lag_cap_mps') is not None and prior.get('lag_cap_mps') is not None)
                lag_area += .5*dt*(abs(ask['eas']-p['eas'])+
                                   abs(last['command']['eas']-last['pose']['eas']))
        status = row.get('health', {}).get('watchdog')
        if status is not None:
            watchdog.append(status['margin_ms'])
        last = row
    if watchdog and (len(watchdog)!=len(rows) or not all(math.isfinite(x) and x>=0 for x in watchdog)):
        raise ValueError('Watchdog evidence incomplete')
    return dict(max_drop_m=round(alt0-minimum,3), follow_s=round(elapsed,4),
                mean_request_gap_mps=round(lag_area/elapsed,4) if elapsed else None,
                limited_s=round(limited,4), cap_available_s=round(capped,4),
                minimum_margin_ms=min(watchdog,default=None), watchdog_samples=len(watchdog))
