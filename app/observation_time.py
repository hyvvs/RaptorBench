"""Offline survey coverage in seconds from consecutive ACTIVE requests."""
import math


def measure(rows,goal,tolerance=5.):
    """Count only bounded intervals whose endpoints both support the claim.

    The tighter measure requires the whole reported uncertainty envelope at
    each endpoint to fit inside the selected band. No carry through a gap.
    """
    def number(x):
        return type(x) in (float,int) and math.isfinite(x)
    if not number(tolerance) or tolerance<=0 or (goal is not None and
            (not number(goal) or goal<=0)):
        raise ValueError('Enter a positive distance goal and review tolerance.')
    visible=follow=near=inside=unknown=longest=run=0.
    shortfall=lag=0.
    previous=None
    for row in rows:
        t=row['t']
        d=row.get('d')
        error=row.get('range_uncertainty')
        if not number(t) or previous and t<=previous[0]:
            raise ValueError('Invalid or non-increasing observation time.')
        seen=number(d) and d>0 and not row.get('weak') and row['state'] not in ('SEARCH','LOST')
        tracking=seen and row['state']=='FOLLOW'
        close=tracking and goal is not None and abs(d-goal)<=tolerance
        whole=close and number(error) and error>=0 and abs(d-goal)+error<=tolerance
        # A diagnostic, not a finding of motor saturation. Require a
        # whole unbroken two seconds before counting an episode.
        requested,actual=row.get('requested'),row.get('actual')
        behind=(tracking and goal is not None and d>goal+tolerance and number(requested)
                and number(actual) and requested-actual>=2.)
        if previous:
            pt,was,tracked,matched,covered,slow=previous
            dt=t-pt
            if dt<.25-1e-9 and slow and behind:
                lag+=dt
            else:
                if lag>=2.-1e-8:
                    shortfall+=lag
                lag=0.
            if dt>=.25-1e-9:
                unknown+=dt
                run=0.
            else:
                visible+=dt*(seen and was)
                follow+=dt*(tracking and tracked)
                near+=dt*(close and matched)
                run=run+dt if whole and covered else 0.
                if run:
                    inside+=dt
                    longest=max(longest,run)
        previous=(t,seen,tracking,close,whole,behind)
    if lag>=2.-1e-8:
        shortfall+=lag
    def rounded(seconds):
        return round(seconds,4)
    return dict(span_s=rounded(rows[-1]['t']-rows[0]['t']) if rows else 0.,
                visible_s=rounded(visible),follow_s=rounded(follow),unknown_gap_s=rounded(unknown),
                speed_shortfall_s=rounded(shortfall) if goal is not None else None,
                tolerance_m=tolerance,within_s=rounded(near) if goal is not None else None,
                supported_s=rounded(inside) if goal is not None else None,
                longest_s=rounded(longest) if goal is not None else None)
