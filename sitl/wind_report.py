"""Cross-check measured pitot TAS, simulator velocity and the requested wind.

No data from this audit goes into the flight controller. Only the local SIH
simulator knows the wind. SIH's sensor adds approximately 0.2 m/s noise.
"""
import math
import numpy as np


def require(condition,message):
    if not condition:
        raise ValueError(message)


def flow(profile,t,height):
    """Horizontal air motion, positive north and east, matching sih_wind.hpp."""
    h=np.clip(height/2.,0.,1.)
    layer=h*h*(3.-2.*h)
    if profile=='gust':
        return layer*(1.+.8*np.sin(.7*t)),layer*(-.5+.5*np.sin(.37*t))
    n,e={'calm':(0.,0.),'head':(0.,-1.5),'tail':(0.,1.),'cross':(1.5,0.)}[profile]
    return n*layer,e*layer


def field(profile,t,height):
    """Independent 3D reference for the 5.5 SIH wind field, in NED."""
    if not profile.startswith('field-'):
        return (*flow(profile,t,height),np.zeros_like(t))
    seed=int(profile[6:])
    phase=t*.34+math.radians(seed%360)
    a=math.radians(seed%360)
    h=np.clip(height/2.,0.,1.)
    layer=h*h*(3.-2.*h)
    shear=np.clip((height-20.)/12.,-1.,1.)
    along=.9+.1*((seed//7)%8)
    side=.24*np.sin(phase*1.7)
    down=0.
    mode=seed%7
    if mode==0:
        side=0.
    elif mode==1:
        along+=.85*np.tanh(4.*np.sin(phase))
    elif mode==2:
        side+=.38*np.sin(t*2.7)+.23*np.sin(t*4.3+a)
        down=.22*np.sin(t*1.7+a)
    elif mode in (3,4):
        down=(.75 if mode==4 else -.75)*np.maximum(0.,np.sin(phase))
    elif mode==5:
        along+=.65*shear
        side+=.35*shear
    else:
        along+=.45*np.sin(phase)
        down=.32*np.cos(phase*1.4)
    return (layer*(along*math.cos(a)-side*math.sin(a)),
            layer*(along*math.sin(a)+side*math.cos(a)),layer*down)


def measure(log,profile,begin,end):
    """Times are PX4 boot seconds. Require the complete interval under test."""
    air=log.get_dataset('airspeed').data
    truth=log.get_dataset('vehicle_local_position_groundtruth').data
    times=np.asarray(air['timestamp_sample'],dtype=float)/1e6
    keep=(times>=begin)&(times<=end)
    t=times[keep]
    observed=np.asarray(air['true_airspeed_m_s'],dtype=float)[keep]
    require(len(t)>30 and t[0]-begin<=.15 and end-t[-1]<=.15
            and np.all((np.diff(t)>0)&(np.diff(t)<=.15))
            and np.isfinite(observed).all() and np.all(observed>0),'Missing wind test pitot coverage')
    source=np.asarray(truth['timestamp'],dtype=float)/1e6
    l=max(0,int(np.searchsorted(source,t[0]))-1)
    r=int(np.searchsorted(source,t[-1]))+1
    window=source[l:r]
    require(len(window)>1 and window[0]<=t[0] and t[-1]<=window[-1]
            and np.all((np.diff(window)>0)&(np.diff(window)<.1)),
            'Missing SIH velocity during wind test')
    z,vn,ve,vd=[np.interp(t,window,np.asarray(truth[field],dtype=float)[l:r])
                for field in ('z','vx','vy','vz')]
    require(all(np.isfinite(v).all() for v in (z,vn,ve,vd)),'Invalid SIH velocity')
    n,e,d=field(profile,t,-z)
    predicted=np.sqrt((vn-n)**2+(ve-e)**2+(vd-d)**2)
    calm=np.sqrt(vn**2+ve**2+vd**2)
    def rms(x):
        return float(np.mean(x*x)**.5)
    err=rms(observed-predicted)
    require(err<.30,'Pitot and air-relative velocity disagree')
    return dict(samples=len(t),pitot_rmse_mps=round(err,4),
                still_air_rmse_mps=round(rms(observed-calm),4),
                expected_tas_change_rms_mps=round(rms(predicted-calm),4),
                wind_speed_range_mps=[round(float(op(np.sqrt(n*n+e*e+d*d))),3) for op in (np.min,np.max)])


def report(log,scenario,survey_start,survey_end,touchdown):
    profile=scenario['wind']
    frames=log.get_dataset('position_setpoint_triplet').data
    landing=next(int(t)/1e6 for t,v,k in zip(frames['timestamp'],frames['current.valid'],
                                             frames['current.type']) if v and k==4)
    contact=touchdown['first_ground_sample_us']/1e6
    survey=measure(log,profile,survey_start,survey_end)
    final=measure(log,profile,landing+1.,contact-.15)
    if profile!='calm':
        require(any(row['expected_tas_change_rms_mps']>.3 and
                    row['still_air_rmse_mps']>row['pitot_rmse_mps']+.1 for row in (survey,final)),
                'No measured distinction from still air')
    params=log.initial_parameters
    require(math.isclose(params['FW_LND_FL_TIME'],scenario['flare_time'],abs_tol=.0001)
            and math.isclose(params['FW_T_SPDWEIGHT'],scenario.get('speed_weight',1.),abs_tol=.0001)
            and math.isclose(params['FW_LND_FLALT'],scenario.get('flare_height',.5),abs_tol=.0001)
            and ('flare_pitch' not in scenario or
                 math.isclose(params['FW_LND_FL_PMIN'],scenario['flare_pitch'],abs_tol=.0001))
            and math.isclose(params['FW_LND_FL_SINK'],.25,abs_tol=.0001),'Unexpected simulated flare setup')
    return dict(profile=profile,survey=survey,final=final)
