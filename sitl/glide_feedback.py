"""Check the effective height-rate gain against PX4's recorded TECS states.

For an unsaturated altitude controller, height_rate_setpoint equals the
height error divided by the time constant plus the reference rate times
feedforward. A parameter or console marker alone cannot establish that the
controller followed the expected law.
"""
import math

import numpy as np


def require(ok, message):
    if not ok:
        raise ValueError(message)


def gain(tecs,position,start,end,expected):
    stamps=np.asarray(tecs['timestamp'],dtype=np.int64)
    selected=(stamps>=start)&(stamps<=end)
    t=stamps[selected]
    require(len(t)>10 and t[0]-start<500000 and end-t[-1]<500000
            and np.all((np.diff(t)>0)&(np.diff(t)<500000)),'Incomplete TECS gain evidence')
    local=np.asarray(position['timestamp'],dtype=np.int64)
    first=max(0,int(np.searchsorted(local,t[0]))-1)
    last=int(np.searchsorted(local,t[-1]))+1
    window=local[first:last]
    require(len(window)>1 and window[0]<=t[0] and window[-1]>=t[-1] and
            np.all((np.diff(window)>0)&(np.diff(window)<500000)),'Incomplete local altitude history')
    h=np.asarray(position['ref_alt'])[first:last]-np.asarray(position['z'])[first:last]
    current=np.interp(t,window,h)
    ref,tau,rate,output,direct=(np.asarray(tecs[k],dtype=float)[selected] for k in
            ('altitude_reference','altitude_time_constant','height_rate_reference',
             'height_rate_setpoint','height_rate_direct'))
    require(all(np.isfinite(x).all() for x in (ref,current,tau,rate,output)) and np.all(tau>0),
            'Invalid TECS observations')
    # Exclude direct vertical-rate requests and nearly constant height.
    use=np.isnan(direct)&(np.abs(rate)>.2)
    require(use.sum()>=10,'Insufficient changing altitude for gain verification')
    fitted=((output-(ref-current)/tau)[use])/rate[use]
    observed=float(np.median(fitted))
    share=float(np.mean(np.abs(fitted-expected)<.05))
    require(abs(observed-expected)<.025 and share>=.90,
            f'Unexpected TECS height rate response {observed:.3f}, expected {expected:.3f}')
    return dict(samples=int(use.sum()),median_gain=round(observed,4),agreement=round(share,4))


def verify(log,review,start_s,end_s,contact_us):
    params=log.initial_parameters
    require(review['site'].get('terrain_glide') is True and params['FW_LND_USETER']==2
            and params['FW_LND_ABORT']==3 and params['FW_LND_TD_TIME']==-1
            and math.isclose(params['FW_T_HRATE_FF'],.3,abs_tol=1e-5),'Incorrect landing configuration')
    for key in ('FW_LND_USETER','FW_LND_ABORT','FW_T_HRATE_FF','FW_LND_THRTC_SC','FW_T_ALT_TC'):
        require(math.isclose(params[key],review['px4_parameters'][key],abs_tol=1e-5),
                'Landing readback mismatch for '+key)
    frames=log.get_dataset('position_setpoint_triplet').data
    land=next(int(t) for t,v,ok in zip(frames['timestamp'],frames['current.type'],
                                      frames['current.valid']) if ok and v==4)
    tecs=log.get_dataset('tecs_status').data
    position=log.get_dataset('vehicle_local_position').data
    return dict(survey=gain(tecs,position,(start_s+1)*1e6,(end_s-1)*1e6,.3),
                final=gain(tecs,position,land+6_000_000,contact_us-4_000_000,.3))
