"""Reconstruct the SIH final approach from independent PX4 topics.

The fixture's patch is flat. Only use SIH truth to score the estimates,
never to reconstruct the altitude request or to guide the aircraft.
"""
import math
from pathlib import Path
import sys

import numpy as np
if __package__:
    from .ulog_timeline import TopicView
else:
    from ulog_timeline import TopicView

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app'))
from survey_map import _plane


def _check(condition,message):
    if not condition:
        raise ValueError(message)


def _samples(topics,topic,times,fields):
    """Align the estimator and truth topics with the setpoint stream."""
    data=topics.read(topic)
    t=np.asarray(data['timestamp'],dtype=np.int64)
    _check(len(t)>1 and np.all(np.diff(t)>0),f'Invalid {topic} clock')
    i=max(0,int(np.searchsorted(t,times[0]))-1)
    j=int(np.searchsorted(t,times[-1]))+1
    window=t[i:j]
    _check(window[0]<=times[0] and window[-1]>=times[-1] and np.all(np.diff(window)<500000),
           f'Incomplete {topic} during final')
    columns=[]
    for field in fields:
        values=np.asarray(data[field][i:j],dtype=float)
        _check(len(values)==len(window) and np.isfinite(values).all(),f'Invalid {topic}.{field}')
        if field=='dist_bottom_valid':
            _check(np.all(values[window>=times[0]]==1),'Invalid bottom range during final')
        columns.append(np.interp(times,window,values))
    return columns


def report(log,review,contact_us,*,bounded_lead=False):
    """Check glide setpoints before flare, then score the switch to sink rate."""
    params=log.initial_parameters
    mode=params['FW_LND_USETER']
    _check(mode in (1,2) and mode==review['px4_parameters']['FW_LND_USETER'],
           'Inconsistent landing terrain mode')
    frames=log.get_dataset('position_setpoint_triplet').data
    land=next((i for i,(ok,k) in enumerate(zip(frames['current.valid'],frames['current.type']))
               if ok and k==4),None)
    _check(land is not None and frames['previous.valid'][land],'Missing final approach segment')
    start=int(frames['timestamp'][land])
    landing=float(frames['current.alt'][land])
    rise=float(frames['previous.alt'][land])-landing
    ground=review['site']['landing_height_m']
    project=_plane(review['plan']['land'][:2])
    def point(prefix):
        return np.array(project(tuple(float(frames[prefix+'.'+f][land]) for f in ('lat','lon')),prefix))
    end=point('current')
    axis=end-point('previous')
    length=np.linalg.norm(axis)
    _check(length>0 and rise>0 and 0<params['FW_LND_ANG']<90,'Invalid glide slope')
    axis/=length
    slope=min(rise/length,math.tan(math.radians(params['FW_LND_ANG'])))
    right=np.array([axis[1],-axis[0]])

    sp=log.get_dataset('fixed_wing_longitudinal_setpoint').data
    times=np.asarray(sp['timestamp'],dtype=np.int64)
    # Omit the mode switch, then keep every request until first contact.
    mask=(times>=start+1_000_000)&(times<=contact_us)
    times=times[mask]
    zsp=np.asarray(sp['altitude'],float)[mask]
    rate=np.asarray(sp['height_rate'],float)[mask]
    _check(len(times)>2 and times[0]<start+1_500_000 and times[-1]>contact_us-500_000
           and np.all((np.diff(times)>0)&(np.diff(times)<500_000))
           and np.isfinite(zsp).all(),'Incomplete final altitude requests')
    # PX4 sends NaN height_rate for altitude control. The first finite
    # height_rate marks flare. Later altitude values are no longer the target.
    flare=np.flatnonzero(np.isfinite(rate))
    _check(len(flare)>0 and flare[0]>0 and np.isnan(rate[:flare[0]]).all()
           and np.isfinite(rate[flare[0]:]).all(),'Missing or discontinuous flare')
    j=int(flare[0])
    topics=TopicView(log)
    def position(topic):
        lat,lon,alt=_samples(topics,topic,times,('lat','lon','alt'))
        xy=np.array([project((float(y),float(x)),topic) for y,x in zip(lat,lon)])-end
        return xy@axis,xy@right,alt
    along,cross,alt=position('vehicle_global_position')
    truth_along,truth_cross,truth_alt=position('vehicle_global_position_groundtruth')
    distance,_=_samples(topics,'vehicle_local_position',times,('dist_bottom','dist_bottom_valid'))
    _check(np.all(distance>=0),'Negative bottom range')
    relative=np.minimum(-along*slope,rise)
    # Match the PX4 level-until-intercept rule for both candidate references.
    absolute=np.minimum(alt,landing+relative)
    plain=np.minimum(alt,alt-distance+relative)
    lead=np.zeros_like(relative)
    if bounded_lead:
        _check(mode==2,'The bounded lead requires terrain-relative glide')
        speed=params['FW_LND_AIRSPD'] if params['FW_LND_AIRSPD']>0 else params['FW_AIRSPD_MIN']
        delay=(1.-params['FW_T_HRATE_FF'])*params['FW_T_ALT_TC']*params['FW_LND_THRTC_SC']
        _check(math.isfinite(speed) and speed>0 and math.isfinite(delay),'Missing glide parameters')
        sink=speed*slope/math.sqrt(1.+slope*slope)
        advance=min(.5,sink*max(0.,min(delay,1.)))
        lead=advance*np.clip((.8-relative/rise)/.4,0.,1.)
    terrain=np.minimum(alt,alt-distance+relative-lead)
    def mean(v):
        return float(np.mean(v[:j]))
    def mae(v):
        return mean(np.abs(v))
    fixed_error=mae(absolute-zsp)
    terrain_error=mae(terrain-zsp)
    expected,other=(fixed_error,terrain_error) if mode==1 else (terrain_error,fixed_error)
    # Logs are asynchronous and the map approximation differs slightly
    # from PX4. Tolerate small residuals. Identical predictions cannot
    # establish which reference actually drove the descent.
    _check(expected<.10 and expected<=other+.02,'Glide request disagrees with selected terrain mode')
    confirmed=other-expected>.02
    _check(mode!=2 or confirmed,'Cannot distinguish terrain glide from waypoint glide')
    plain_error=mae(plain-zsp)
    if bounded_lead:
        _check(plain_error-terrain_error>.10 and lead[:j].max()<=.5 and
               np.count_nonzero(lead[:j]==lead.max())>20,
               'No sustained evidence of bounded glide lead')
    error=distance-(truth_alt-ground)
    return dict(terrain_mode=int(mode),height_rate_feedforward=round(float(params['FW_T_HRATE_FF']),3),
                identical_repeats_removed=topics.removed,
                land_waypoint_minus_patch_m=round(landing-ground,4),
                max_glide_lead_m=round(float(lead[:j].max()),4),
                uncorrected_terrain_setpoint_mae_m=round(plain_error,4),
                glide_samples=j,valid_range_samples=len(times),flare_samples=len(times)-j,
                glide_reference_distinguished=confirmed,
                terrain_glide_setpoint_mae_m=round(terrain_error,4),
                waypoint_glide_setpoint_mae_m=round(fixed_error,4),
                range_mean_error_m=round(mean(error),4),range_mae_m=round(mae(error),4),
                range_peak_abs_error_m=round(float(np.max(np.abs(error))),4),
                mean_estimated_altitude_above_request_m=round(mean(alt-zsp),4),
                mean_truth_above_glide_m=round(mean(truth_alt-ground-relative),4),
                along_position_mae_m=round(mae(along-truth_along),4),
                cross_position_mae_m=round(mae(cross-truth_cross),4),
                seconds_from_flare_to_contact=round((int(contact_us)-int(times[j]))/1e6,4),
                flare_truth_height_m=round(float(truth_alt[j])-ground,4),
                flare_truth_along_m=round(float(truth_along[j]),4),
                flare_truth_cross_m=round(float(truth_cross[j]),4))
