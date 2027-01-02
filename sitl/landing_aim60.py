"""6.0 landing aim for the eastbound SIH 10041 test fixture only.

The historical mark remains the origin for *both* independent checks.
No real mission input or aircraft connection is used here.
"""
import math

# The mark is unchanged at PX4 readback resolution. See landing_series.PROJECT.
MARK = (47.3962129, 8.5479784)
# 1.4 m west, rounded to the closest 1e-7 degree of longitude.
AIM = (47.3962129, 8.5479599)
ORBIT = (47.3954484, 8.5412888)


def record():
    return dict(reference=list(MARK),command=list(AIM),lead_m=1.4)


def prepare(doc):
    """Adjust the command before the usual full plan and PX4 readback checks."""
    orbit,land=doc['mission']['items'][-2:]
    def point(item):
        return tuple(round(coord,7) for coord in item['params'][4:6])
    if not (land['command']==21 and point(land)==MARK and land['params'][6]==0.
            and orbit['command']==31 and point(orbit)==ORBIT and orbit['params'][1]==85.
            and orbit['params'][6]==34.):
        raise ValueError('Landing aim requires the original eastbound precision fixture')
    land['params'][4:6]=AIM
    return record()


def confirm(plan,scenario,frames):
    """Verify what PX4 selected. A claimed offset alone is insufficient."""
    commanded=tuple(plan['land'][:2])
    if 'landing_aim' not in scenario and commanded!=AIM:
        return  # Historical runs retain independent absolute endpoint checks.
    if (scenario.get('landing_aim')!=record() or commanded!=AIM
            or tuple(plan['approach'][:2])!=ORBIT or plan['approach_radius_m']!=85.):
        raise ValueError('Different landing aim or surveyed reference')
    active=[i for i,(valid,kind) in enumerate(zip(frames['current.valid'],frames['current.type'],strict=True))
            if valid and kind==4]
    if not active or not all(abs(frames[key][i]-coord)<1.e-8
                             for i in active
                             for key,coord in zip(('current.lat','current.lon'),AIM)):
        raise ValueError('PX4 did not select the expected landing aim')


def reference(plan):
    """Evaluate contact and corridor against the pre-existing tangent and mark."""
    if tuple(plan['land'][:2])!=AIM:
        return plan
    from survey_map import _plane
    e,n=_plane(MARK)(plan['approach'][:2],'SIH approach orbit')
    r=plan['approach_radius_m']
    distance=math.sqrt(e*e+n*n-r*r)
    course=math.degrees(math.atan2(-e,-n)+math.atan2(r,distance))%360.
    return dict(plan,land=[*MARK,plan['land'][2]],approach_deg=course,approach_m=distance)
