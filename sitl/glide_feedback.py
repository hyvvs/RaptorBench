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


def gain(tecs,position,start,end,expected,*,level_search=False,ordinary_tau=None):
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
    if ordinary_tau is not None:
        require(np.all(np.abs(tau-ordinary_tau)<.01),'Unexpected prelanding time constant')
    # Exclude direct vertical-rate requests and nearly constant height.
    use=np.isnan(direct)&(np.abs(rate)>.2)
    if level_search and use.sum()<10:
        # A perfectly level search has almost no rate excitation. Verify
        # the entire response without dividing by a near-zero reference.
        # This is never sufficient by itself to establish the gain.
        residual=output-(ref-current)/tau-expected*rate
        peak=float(np.max(np.abs(residual)))
        require(np.isnan(direct).all() and peak<.01 and
                np.all(np.abs(residual[use]/rate[use])<.05),
                'Unexpected TECS height rate response during level search')
        return dict(samples=int(use.sum()),median_gain=None,agreement=None,
                    level_samples=len(t),max_residual_mps=round(peak,6))
    require(use.sum()>=10,'Insufficient changing altitude for gain verification')
    fitted=((output-(ref-current)/tau)[use])/rate[use]
    observed=float(np.median(fitted))
    share=float(np.mean(np.abs(fitted-expected)<.05))
    require(abs(observed-expected)<.025 and share>=.90,
            f'Unexpected TECS height rate response {observed:.3f}, expected {expected:.3f}')
    return dict(samples=int(use.sum()),median_gain=round(observed,4),agreement=round(share,4))


def verify(log,review,start_s,end_s,contact_us,*,blocked_return=False):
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
    tau=params['FW_T_ALT_TC'] if blocked_return else None
    result=dict(survey=gain(tecs,position,(start_s+1)*1e6,(end_s-1)*1e6,.3,
                            level_search=blocked_return,ordinary_tau=tau),
                final=gain(tecs,position,land+6_000_000,contact_us-4_000_000,.3))
    if result['survey']['median_gain'] is None:
        # Only the blocked-route search may use an independently measured
        # ordinary TECS response after Return and before LAND. Keep final
        # descent completely separate and exclude both transition margins.
        status=log.get_dataset('vehicle_status').data
        times=np.asarray(status['timestamp'],dtype=np.int64)
        nav=np.asarray(status['nav_state'])
        rtl=np.flatnonzero(nav==5)
        require(len(rtl)>0,'Missing Return for prelanding gain verification')
        start=int(times[rtl[0]])
        keep=(times>=start)&(times<land)
        t=times[keep]
        require(0<=start-end_s*1e6<2_000_000 and len(t)>2 and land-t[-1]<=600_000
                and np.all((np.diff(t)>0)&(np.diff(t)<=600_000)) and np.all(nav[keep]==5),
                'Unverified Return interval for prelanding gain verification')
        result['return']=gain(tecs,position,start+1_000_000,land-1_000_000,.3,ordinary_tau=tau)
    return result
