"""One-scan latency and simulated rectified disparity for SIH camera trials.

This is an analytic sensor, distinct from the independent image detector audit.
Only measured geometry and its uncertainty enter the app. A dropped or ambiguous
sample cannot retain a range or inherit an older identity.
"""
from dataclasses import replace
import math
import random

import vision55


def measured(sample, seed, elapsed):
    if sample.state!='tracking':
        return sample
    x,y,z = sample.xyz_frd
    rng = random.Random((seed<<32) ^ round(elapsed*1000))
    scale = vision55.FOCAL * vision55.BASELINE
    # Controlled calibration sweep. Full weather, misses, latency spikes
    # and association challenges are separate image replay experiments.
    sigma = .012 + .004*(seed%6)
    calibration = .008*math.sin(seed)
    disparity = scale/x + calibration + rng.gauss(0.,sigma)
    u = vision55.WIDTH/2 + vision55.FOCAL*(y+vision55.BASELINE/2)/x + rng.gauss(0.,.35)
    v = vision55.HEIGHT/2 + vision55.FOCAL*z/x + rng.gauss(0.,.35)
    m = vision55._measurement(u,v,disparity,3*sigma+.008,.96,{})
    xyz = m['xyz']
    if xyz is None:
        return replace(sample,state='uncertain',xyz_frd=None,range_m=None,near_m=None,
                       far_m=None,confidence=None,identity=None,encounter=None,ray_frd=None)
    d = m['distance_m']
    return replace(sample,xyz_frd=xyz,range_m=d,near_m=m['near_m'],far_m=m['far_m'],
                   ray_frd=tuple(r/d for r in xyz))


def movement(elapsed, seed):
    """Small, smooth variations on the turning reference, in longitudinal,
    lateral and vertical metres. Freeze phase at eight seconds for baseline.
    """
    t = max(0.,elapsed-8.)
    w = .20+.025*(seed%8)
    return (1.8*(1.-math.cos(w*t)), 2.*math.sin(.5*w*t)**2*math.sin(w*t+seed),
            (.28+.09*(seed%5))*(1.-math.cos(.85*w*t)))
