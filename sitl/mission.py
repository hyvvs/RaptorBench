"""Private, headless PX4 SITL regression. No serial or remote aircraft option."""
from contextlib import contextmanager
from dataclasses import replace
import long_survey
import lateral_exercise
import startup_health
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time as wall
import struct
from contextlib import ExitStack
from unittest.mock import patch
from types import SimpleNamespace as NS

import numpy as np
from pymavlink.dialects.v20 import common as c

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'app'))
import field_area, field_plan, local_guidance, px4_bridge, runway_link, runway_session
import integrated_session, survey_link, bird_stream, livox_input

import area_guard, area_readback, flight_input, hand_launch

class SimClock:
    def __init__(self):
        self.fd=os.memfd_create('raptor_sitl_clock')
        os.ftruncate(self.fd,16)
        self.last=0
        self.ack=0
        self.paced=False
        self.progress=wall.monotonic()
    def monotonic_ns(self):
        stamp,=struct.unpack('=Q',os.pread(self.fd,8,0))
        if stamp<self.last: raise RuntimeError("PX4 simulation clock reversed")
        if stamp>self.last:
            self.last,self.progress=stamp,wall.monotonic()
        if wall.monotonic()-self.progress>15: raise TimeoutError("PX4 simulation stopped")
        if not self.paced:
            self._grant(stamp)
        return stamp
    def monotonic(self):
        return self.monotonic_ns()/1e9
    def _grant(self,through):
        # Offset 8 is the host's scheduling watermark. Offset 0 is the
        # PX4 clock and is only ever written by the simulator itself.
        if through>self.ack:
            os.pwrite(self.fd,struct.pack("=Q",through),8)
            self.ack=through
    def handoff(self,channel):
        now=self.monotonic_ns()
        # The SIH fixture permits 40 ms of lead before survey activation
        # and 10 ms when active. Keep the 10 ms allowance throughout
        # priming, including ground review, arming and the climb. A read
        # with buffered bytes never advances this grant. Outstanding
        # grants stay monotonic. READY restores native session pacing.
        priming=channel is not None and channel.state=='PRIMING'
        self._grant(now-30_000_000 if priming else now)

time=wall

@contextmanager
def clock(slowdown_intervals=0):
    # Keep the host process clock unchanged. Override the time dependency
    # only in this test's imported controller modules, restoring it on exit.
    with ExitStack() as stack:
        if slowdown_intervals not in (0,2,4):
            raise ValueError('Invalid SIH slowdown comparison')
        stack.enter_context(patch.object(local_guidance.Planner,'slowdown_intervals',slowdown_intervals))
        timer=SimClock()
        stack.callback(os.close,timer.fd)
        for module in (sys.modules[__name__],runway_link,runway_session,hand_launch,
                       area_guard,area_readback,flight_input,px4_bridge,integrated_session,survey_link):
            if hasattr(module,'time'):
                stack.enter_context(patch.object(module,'time',timer))
        yield timer

# These numbers are test fixtures for SIH model 10041, never aircraft settings.
PARAMS = dict(COM_RC_IN_MODE=0, RWTO_TKOFF=0, FW_LAUN_DETCN_ON=1, FW_LAUN_AC_THLD=30,
              FW_LAUN_AC_T=0.0625, FW_LAUN_MOT_DEL=0.125, COM_DISARM_PRFLT=12, GF_ACTION=3,
              FW_LND_USETER=1, FW_LND_ABORT=3, NAV_FW_ALT_RAD=4, NAV_FW_ALTL_RAD=2, RTL_TYPE=1,
              RTL_RETURN_ALT=46, MIS_LND_ABRT_ALT=38, FW_LND_ANG=6, NAV_LOITER_RAD=65,
              SIM_BAT_DRAIN=1200, MAV_PROTO_VER=2, FW_AIRSPD_TRIM=12.5, FW_THR_TRIM=0.90, FW_AIRSPD_MAX=23, FW_AIRSPD_MIN=9)
LAT,LON,ALT = 47.397742,8.545594,488.
def coord(n,e,h):
    return [LAT+n/111180., LON+e/75490., h]

def plan(higher_approach=False):
    def item(cmd,args,n,e,h):
        return dict(type='SimpleItem',autoContinue=True,command=cmd,frame=2 if cmd==189 else 3,
                    params=args+([0,0,0] if cmd==189 else coord(n,e,h)))
    return dict(fileType='Plan',version=1,groundStation='QGroundControl',
                geoFence=dict(version=2,polygons=[],circles=[dict(version=1,inclusion=True,
                    circle=dict(center=[LAT,LON],radius=1500.))]),
                rallyPoints=dict(version=1,points=[]),
                mission=dict(firmwareType=12,vehicleType=1,version=2,
                   plannedHomePosition=[LAT,LON,ALT],items=[
                    item(22,[0.,0.,0.,None],259,0,42.),
                    item(17,[0.,0.,95.,None],389,0,42.),
                    item(189,[0.,0.,0.,0.],0,0,0),
                    item(31,[1.,85.,0.,1.],-255,-325,34. if higher_approach else 22.),
                    item(21,[0.,0.,0.,0.],-170,180,0.)]))

def profile():
    return field_plan.Site(0.,10.,20.,42.,12.,6.,65.,35.,130.,90.,150.,ALT,6.,3.,40.,
                           125.,240.,30.,.0625,.125,12.)

def limits():
    return local_guidance.Limits(9.1,15.,20.,23.,1.5,65.,6.,ALT+7,ALT+42,ALT+85,
                                 22.,.35,3.,4.,34.,45.,14.,3.,1.,12.,20.)

def port_number():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('127.0.0.1',0))
        return probe.getsockname()[1]

class Loopback:
    def __init__(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1',0))
        self.peer = port_number()
        self.socket.connect(('127.0.0.1',self.peer))
        self.socket.settimeout(.002)
        self.backlog = bytearray()
        self.sender = c.MAVLink(self,srcSystem=survey_link.GCS,srcComponent=survey_link.COMPONENT)
        self.gcs = 0.
        self.child = None
        self.channel = None

    @property
    def in_waiting(self):
        # Emulate the serial receive queue, including multiple datagrams
        # available together. The controller checks its backlog before use.
        while len(self.backlog)<4097 and select.select([self.socket],[],[],0)[0]:
            self.backlog.extend(self.socket.recv(65535))
        return len(self.backlog)

    def write(self,data):
        if self.child is None or self.child.poll() is not None:
            raise RuntimeError("Local PX4 process is absent.")
        return self.socket.send(data)

    def read(self,n):
        # Pace the external participant on I/O boundaries. A burst of
        # clock reads within one controller iteration is not a new step.
        time.paced=True
        # Draining telemetry already received is part of the current step.
        # Keep checking all queued packets before the application transmits.
        if not self.backlog:
            time.handoff(self.channel)
        if time.monotonic() > self.gcs:
            self.gcs = time.monotonic()+.5
            self.sender.heartbeat_send(c.MAV_TYPE_GCS,c.MAV_AUTOPILOT_INVALID,0,0,c.MAV_STATE_ACTIVE)
        if not self.backlog:
            try: self.backlog.extend(self.socket.recv(65535))
            except socket.timeout: return b''
        chunk = self.backlog[:n]
        del self.backlog[:n]
        return bytes(chunk)

    def upload(self,doc):
        decoder = c.MAVLink(None)
        decoder.robust_parsing=True
        for kind,items in [(1,[dict(command=5003,params=[1500.,0.,0.,0.,LAT,LON,0.])]),
                           (0,doc['mission']['items'])]:
            self.sender.mission_count_send(1,1,len(items),kind)
            end=time.monotonic()+8
            sent=set()
            while True:
                if time.monotonic()>end: raise TimeoutError("SITL mission upload")
                ack=False
                for m in decoder.parse_buffer(self.read(65535)) or ():
                    if m.get_srcSystem()!=1 or m.get_srcComponent()!=1 or getattr(m,'mission_type',None)!=kind:
                        continue
                    if m.get_type()=='MISSION_ACK':
                        if m.type!=0 or len(sent)!=len(items): raise ValueError(str(m))
                        ack=True
                    elif m.get_type() in ('MISSION_REQUEST_INT','MISSION_REQUEST'):
                        i=m.seq
                        it=items[i]
                        a,b,d,y,lat,lon,height=it['params']
                        frame=0 if kind else (2 if it['command']==189 else 3)
                        self.sender.mission_item_int_send(1,1,i,frame,it['command'],int(i==0),1,
                             a,b,d,math.nan if y is None else y,round(lat*1e7),round(lon*1e7),height,kind)
                        sent.add(i)
                if ack: break

@contextmanager
def child_cpu(instance):
    """Optionally place the SIH child and its work queues on one allowed CPU.

    On Linux the calling thread's affinity is inherited across exec. Apply
    the mask only around Popen, before PX4 can create any threads. Restore
    the host thread immediately, even when Popen fails. No preexec_fn in
    the multithreaded campaign launcher.
    """
    setting=os.environ.get('RAPTOR_SIM_AFFINITY','0')
    if setting not in ('0','1'):
        raise ValueError('RAPTOR_SIM_AFFINITY must be 0 or 1')
    if setting=='0':
        yield None
        return
    allowed=os.sched_getaffinity(0)
    target=sorted(allowed)[instance%len(allowed)]
    os.sched_setaffinity(0,{target})
    try:
        yield target
    finally:
        os.sched_setaffinity(0,allowed)


@contextmanager
def simulator(build,work,descent_test=False,instance=0,precision=False,wind=None,flare_time=.5,speed_weight=1.,
              flare_height=.6,flare_pitch=4.,sim_speed=1.25,experiment=None):
    binary=build/'bin/px4'
    if not (build/'etc/init.d-posix/airframes/10041_sihsim_airplane').is_file():
        raise ValueError('Use a v1.17.0 PX4 SITL build with SIH.')
    port=Loopback()
    # Dedicated loopback pair. No QGC, serial port, multicast or default ports.
    etc=work/'etc'
    shutil.copytree(build/'etc',etc)
    rc=etc/'init.d-posix/rcS'
    # Run the standard SIH modules through PX4's own interactive shell.
    # This also works on CI hosts without a filesystem daemon socket.
    def defaults(path):
        return [v for line in path.read_text().splitlines()
                if (v:=line.split('#')[0].strip()).startswith('param set-default ')]
    commands=['param select parameters.bson','param set SYS_AUTOSTART 10041']
    commands += [v for line in rc.read_text().splitlines() if
                 (v:=line.split('#')[0].strip()).startswith(('param set CAL_', 'param set SENS_'))]
    commands += defaults(rc)+defaults(etc/'init.d/rc.fw_defaults')+defaults(
        etc/'init.d-posix/airframes/10041_sihsim_airplane')
    # Optional third SIH exercise. Test tracking of the descending altitude
    # reference while leaving mission geometry and acceptance checks alone.
    params=dict(PARAMS)
    if experiment and experiment.get('airframe'):
        import physics55
        params.update(physics55.sih_params(experiment['seed']))
    if precision:
        # PX4 parameters for this local SIH child alone. The field controller
        # checks configuration and never uploads these simulator settings.
        params.update(FW_LND_USETER=2,FW_T_HRATE_FF=.3)
    if wind is not None:
        params.update(FW_LND_FL_TIME=flare_time,FW_T_SPDWEIGHT=speed_weight,
                      FW_LND_FLALT=flare_height,FW_LND_FL_PMIN=flare_pitch)
    if descent_test:
        params.update(FW_LND_THRTC_SC=0.2 if descent_test=="tight" else 0.3)
    commands += [f'param set {k} {v}' for k,v in dict(params,SIH_LOC_LAT0=LAT,SIH_LOC_LON0=LON,
                                                   SIH_LOC_H0=ALT).items()]
    commands += [name+' start' for name in ('dataman','simulator_sih','sensor_baro_sim','sensor_gps_sim',
        'sensor_mag_sim','load_mon','battery_simulator','system_power_simulator','tone_alarm','rc_update',
        'manual_control','sensors','commander','ekf2')]
    commands += ['pwm_out_sim start -m sim']
    commands += [v for line in (etc/'init.d/rc.fw_apps').read_text().splitlines()
                 if (v:=line.split('#')[0].strip())]
    commands += ['navigator start','gyro_calibration start']
    (work/'init.sh').write_text('exit 0\n')
    (etc/'init.d-posix/px4-rc.mavlink').write_text(
        f'mavlink start -x -u {port.peer} -r 1000000 -m custom -f -o {port.socket.getsockname()[1]} -t 127.0.0.1\n'+
        ''.join(f'mavlink stream -r {rate} -s {name} -u {port.peer}\n' for name,rate in
                 # Request fresh pose evidence every 20 ms on the private
                 # simulated link. Retain the normal source and age checks.
                 [('HEARTBEAT',2),('GLOBAL_POSITION_INT',50),('ATTITUDE',50),('VFR_HUD',10),('SYS_STATUS',3),
                  ('EXTENDED_SYS_STATE',5),('HOME_POSITION',2),('BATTERY_STATUS',3)]))
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    env={k:v for k,v in os.environ.items() if not k.startswith(('PX4_', 'RAPTOR_', 'SIH_'))}
    env.update(PX4_SIM_MODEL='sihsim_airplane',PX4_SIMULATOR='sihsim',RAPTOR_SIH_FD=str(child.fileno()),
               RAPTOR_SIM_CLOCK=str(time.fd),PX4_SIM_SPEED_FACTOR=str(sim_speed) if descent_test else '0.95',
               PX4_HOME_LAT=str(LAT),PX4_HOME_LON=str(LON),PX4_HOME_ALT=str(ALT))
    if wind is not None:
        env.update(RAPTOR_SIH_WIND=wind)
    if experiment and experiment.get('surface'):
        import physics55
        env['RAPTOR_SIH_RESISTANCE']=str(physics55.SURFACES[experiment['surface']].friction)
    env.update({'PX4_PARAM_'+k:str(v) for k,v in params.items()})
    with child,(work/'px4.log').open('w') as log,child_cpu(instance) as cpu:
        if cpu is not None:
            print(f'PX4 SIH instance {instance} on CPU {cpu}',file=log,flush=True)
        proc=subprocess.Popen([str(binary),'-i',str(instance),'-s','init.sh','-w',str(work)],stdin=subprocess.PIPE,cwd=work,env=env,stdout=log,
                              stderr=subprocess.STDOUT,pass_fds=(child.fileno(),time.fd),start_new_session=True)
    commands += (etc/'init.d-posix/px4-rc.mavlink').read_text().splitlines()
    logger = 'logger start -e' if wind is not None else 'logger start'
    # Keep a larger SIH log queue during parallel runs. Storage can stall
    # for several simulated seconds. Every recorded dropout still fails.
    commands += [logger+' -b 4096 -p ekf2_timestamps', 'mavlink boot_complete']
    proc.stdin.write(('\n'.join(commands)+'\n').encode())
    proc.stdin.flush()
    port.child=proc
    link=px4_bridge.Channel(parent,runway=True)
    port.channel=link
    try:
        until=time.monotonic()+30.
        while not link.mode_id:
            if time.monotonic()>until or proc.poll() is not None: raise TimeoutError('No SIH fixture')
            link.poll()
            # A 25 ms host sleep at 4x or 6x outlasts the 40 ms simulated
            # preflight lockstep window. Acknowledge more frequently while
            # PX4 starts the estimator and its boot logger.
            wall.sleep(.004)
        # Mode registration can precede MAVLink start. Observe the actual child first.
        while not port.in_waiting:
            if time.monotonic()>until: raise TimeoutError('No simulated MAVLink')
            link.poll()
            wall.sleep(.004)
        yield port,link
    finally:
        if proc.poll() is None:
            os.pwrite(time.fd,struct.pack("=Q",time.last+10**10),8)
            os.killpg(proc.pid,signal.SIGINT)
            try: proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                proc.wait()
        proc.stdin.close()
        link.close()
        port.socket.close()

def rotate(roll,pitch):
    """Aircraft FRD to level FRD, with yaw kept separate."""
    cp,sp,cr,sr=math.cos(pitch),math.sin(pitch),math.cos(roll),math.sin(roll)
    return np.array([[cp,sp*sr,sp*cr],[0,cr,-sr],[-sp,cp*sr,cp*cr]])

class Synthetic:
    """Idealised range returns and stereo samples. Neither is sensor validation."""
    def __init__(self,pilot,channel,*,vertical_test=False,block_at=None):
        self.pilot,self.channel=pilot,channel
        self.experiment=None
        self.views=[]
        self.pending_frame=None
        self.cfg=NS(selection=NS(digest='f'*64,class_id=1,label='synthetic bird'),desired=55.,minimum=12.)
        self.weak_track=False
        self.lateral_test=False
        self.extended=False
        self.vertical_test,self.block_at=vertical_test,block_at
        self.obstacles=[]
        self.generation=1
        self.frame=0
        self.target=self.obstacle=None
        self.last=0.
        # Provide actual synthetic rays above and below each shifted band
        # at the inner sampling station. Two azimuth columns per 5° sector
        # still meet the 3 m spacing limit throughout the 45 m test range.
        step,slope=(2.5,.75) if vertical_test else (1.25,.50)
        angles=np.radians(np.arange(0.,360.,step)+step/2)
        a,z=np.meshgrid(angles,np.arange(-slope,slope+.001,.025))
        self.returns=np.column_stack([np.cos(a).ravel(),np.sin(a).ravel(),z.ravel()])*57.
        self.rear=self.returns[self.returns[:,0]<-55.]
        self.update()

    def update(self):
        now=time.monotonic()
        if now-self.last<.1: return
        self.last=now
        self.frame+=1
        elapsed=now-self.channel.activated if self.channel.active else -1.
        roll=pitch=0.
        if self.channel.seq or self.pilot._before is not None:
            p=self.pilot._pose()
            roll,pitch=p.roll,p.pitch
        if self.weak_track and (long_survey.ambiguous(elapsed) if self.extended else 2.2<=elapsed<2.55):
            self.generation+=1
        base=(self.frame,now,'searching',self.generation,'f'*64,1,'synthetic bird')
        self.image=bird_stream.Sample(*base)
        points=self.returns
        if self.block_at is not None:
            # A search-only flight. Remove forward coverage without inventing
            # a nearby contact or erasing an earlier observation. Rear rays
            # still support some sectors, none large enough for a forward turn.
            if elapsed>=self.block_at:
                points=self.rear
        elif elapsed>=1.:
            direction=np.array([math.sin(p.yaw),math.cos(p.yaw)])
            right=np.array([direction[1],-direction[0]])
            pos=np.array([p.east,p.north])
            if self.target is None:
                self.target=(pos+58.*direction,12.5*direction+1.5*right,p.alt,elapsed)
            origin,velocity,height,epoch=self.target
            delta=origin+velocity*(elapsed-epoch)-pos
            if self.weak_track:
                # A shallow course change and vertical motion after the obstacle.
                turn=max(0.,elapsed-8.)
                if self.extended:
                    delta=origin+long_survey.displacement(velocity,elapsed,elapsed-epoch)-pos
                else:
                    delta+=np.array([velocity[1],-velocity[0]])*.012*turn*turn
                height+=.7*math.sin(1.4*turn)
            if self.experiment and self.experiment.get('camera'):
                from camera_loop55 import movement
                along,side,up=movement(elapsed,self.experiment['seed'])
                unit=velocity/np.linalg.norm(velocity)
                delta+=unit*along+np.array([unit[1],-unit[0]])*side
                height+=up
            vector=np.array([delta@direction,delta@right,p.alt-height])@rotate(roll,pitch)
            xyz=tuple(map(float,vector))
            dist=math.dist(xyz,(0,0,0))
            if self.experiment is not None:
                self.views.append([elapsed,xyz])
            if xyz[0]>0 and abs(xyz[1]/xyz[0])<.7 and abs(xyz[2]/xyz[0])<.55:
                self.image=bird_stream.Sample(*base[:2],'tracking',*base[3:],(1,1),
                    tuple(a/dist for a in xyz),xyz,dist,dist-.7,dist+.7,.96,encounter=1)
            if self.weak_track and (long_survey.ambiguous(elapsed) if self.extended else 2.2<=elapsed<2.55):
                # The camera is still publishing, but cannot distinguish two
                # birds. No synthetic range or direction during this interval.
                self.image=bird_stream.Sample(*base[:2],"ambiguous",*base[3:])
            if elapsed>=5.:
                if self.obstacle is None:
                    course=np.array([p.east_mps,p.north_mps])
                    course/=np.linalg.norm(course)
                    if self.lateral_test:
                        self.obstacle,self.lateral=lateral_exercise.place(p,elapsed,now)
                    else:
                        self.obstacle=pos+36*course+10*np.array([course[1],-course[0]])
                # Echo at the sweep midpoint, transformed into the estimated
                # aircraft body frame for this idealized sensor.
                away=self.obstacle-pos+.049*np.array([p.east_mps,p.north_mps])
                if np.linalg.norm(away)<=95.:
                    points=np.vstack([self.returns,[away@direction,away@right,0.]])
                if self.vertical_test:
                    hits=list(long_survey.vertical_echoes(self.obstacles,p,elapsed,now,direction,right))
                    if hits:
                        points=np.vstack([points,hits])
        if self.experiment and self.experiment.get('camera'):
            from camera_loop55 import measured
            fresh=measured(self.image,self.experiment['seed'],elapsed)
            if self.pending_frame is not None:
                self.image=self.pending_frame
            else:
                self.image=bird_stream.Sample(self.frame-1,now-.1,*base[2:])
            self.pending_frame=fresh
        flu=(points@rotate(roll,pitch))*[1.,-1.,-1.]
        self.cloud=livox_input.Cloud(flu,np.zeros(len(flu),np.uint8),now,self.frame*100_000_000,.098,self.frame,0)

    def scan(self):
        self.update()
        return self.cloud

    def snapshot(self):
        return self.image

class Exercise:
    def __init__(self,pilot,link,site,config,*,vertical_test=False,block_at=None):
        self.cancel=threading.Event()
        self.finish_requested=threading.Event()
        self.can_finish=threading.Event()
        self.automatic,self.config=site,config
        self.status=''
        self.pilot=pilot
        self.camera=Synthetic(pilot,link,vertical_test=vertical_test,block_at=block_at)
        self.scanner=NS(snapshot=self.camera.scan)
        self.printed=self.last=0.
        self.trace=[]

    @property
    def heartbeat(self):
        self._guard()
        return time.monotonic()

    def _guard(self):
        now=time.monotonic()
        if now-self.last > .2:
            seen=self.pilot.link.seen
            g=seen['GLOBAL_POSITION_INT'][2]
            h=seen['HEARTBEAT'][2]
            row=dict(boot_ms=g.time_boot_ms,x=round((g.lon/1e7-LON)*75490,2),y=round((g.lat/1e7-LAT)*111180,2),
                     height=round(g.alt/1000-ALT,2),speed=round(math.hypot(g.vx,g.vy)/100,2),
                     mode=survey_link.mode(h),armed=bool(h.base_mode&128),item=seen['MISSION_CURRENT'][2].seq,
                     landed=seen['EXTENDED_SYS_STATE'][2].landed_state)
            self.trace.append(row)
            self.last=now
            if now-self.printed>2:
                self.printed=now
                print(row,self.status,flush=True)

def fly(build,work,descent_test=False,weak_track=False,higher_approach=False,survey_seconds=12.,
        *,vertical_test=False,blocked_return=False,instance=0,precision=False,wind=None,flare_time=.5,speed_weight=1.,
        slowdown_intervals=0,flare_height=.6,flare_pitch=4.,sim_speed=1.25,experiment=None):
    p=work/'fixture.plan'
    doc,site,config=plan(higher_approach),profile(),limits()
    if precision:
        if descent_test!="tight" or not higher_approach:
            raise ValueError("Use the tested high approach and tight descent fixture for this comparison.")
        site=replace(site,terrain_glide=True)
    if wind is not None and not precision:
        raise ValueError('The wind comparison requires --precision.')
    if wind is not None:
        import landing_aim60
        landing_aim=landing_aim60.prepare(doc)
    if vertical_test and blocked_return:
        raise ValueError('The vertical and blocked-return scenarios are separate flights.')
    weak_track=(weak_track or vertical_test) and not blocked_return
    extended=survey_seconds>12.
    if not (survey_seconds==12. or 30<=survey_seconds<=180 and (weak_track or blocked_return)):
        raise ValueError('Choose a long survey scenario with 30 to 180 survey seconds, or use 12 seconds.')
    if vertical_test and survey_seconds<70.:
        raise ValueError('Choose at least 70 survey seconds for both vertical test points.')
    # Give the blocked survey time to request Return before the normal timeout.
    config=replace(config,duration_s=survey_seconds+(10. if blocked_return else 0.))
    p.write_text(json.dumps(doc))
    field_plan.load(p,field_area.load_area(p),config,site)
    binary_hash=hashlib.sha256((build/'bin/px4').read_bytes()).hexdigest() if wind is not None else None
    with clock(slowdown_intervals),simulator(build,work,descent_test,instance,precision,wind,flare_time,speed_weight,
                                                      flare_height,flare_pitch,sim_speed,experiment) as (port,link):
        port.upload(doc)
        pilot=runway_link.AutomaticPilot(port,1,threading.Event(),p,config,site,link)
        until=time.monotonic()+35
        while link.vehicle!='GROUND' or time.monotonic()<until-32:
            pilot.pump()
            link.poll()
            if time.monotonic()>until: raise TimeoutError("PX4 flight checks")
        if wind is not None:
            standby_wait=startup_health.await_standby(pilot,link,time.monotonic,until)
        print(pilot.inspect(),flush=True)
        extra={}
        if wind is not None:
            extra.update(wind=wind,speed_weight=speed_weight,release_check=True,standby_wait_s=standby_wait,
                         landing_aim=landing_aim,
                         flare_height=flare_height,flare_pitch=flare_pitch,sim_speed=sim_speed,
                         pose_wait_s=integrated_session.POSE_WAIT_S,home_filter=True,view_compensation=True,
                         retain_point_extents=True,px4_sha256=binary_hash,
                         reference_floor_mps=round(local_guidance.reference_floor(config.cruise_eas,config),4),
                         slowdown_reserve=bool(slowdown_intervals),slowdown_intervals=slowdown_intervals,
                         flare_time=flare_time,startup=startup_health.prepare(work,pilot,link,time.monotonic))
        if experiment:
            extra['experiment']=experiment
            # Start the five-second ground review between the fixture's
            # 2 Hz heartbeat edges. A split mode/arming sample is still
            # a rejection. Never mask a heartbeat, or retry a command.
            deadline=time.monotonic()+1.1
            while True:
                pilot.pump()
                link.poll()
                pilot._ground()
                age=time.monotonic()-pilot.link.seen['HEARTBEAT'][0]
                if .08<=age<=.18:
                    extra['ground_heartbeat_age_s']=age
                    break
                if time.monotonic()>=deadline:
                    raise TimeoutError('No fresh stationary ground heartbeat')
        job=Exercise(pilot,link,site,config,vertical_test=vertical_test,
                     block_at=survey_seconds if blocked_return else None)
        if experiment:
            job.camera.experiment=experiment
        job.camera.weak_track=weak_track
        job.camera.extended=extended
        job.camera.lateral_test=wind is not None
        (work/'scenario.json').write_text(json.dumps(dict(extra,version='5.5' if extra else '5.2',precision=precision,weak_track=weak_track,
              bounded_glide_lead=precision,survey_seconds=survey_seconds,
              vertical_test=vertical_test,blocked_return=blocked_return,duration_s=config.duration_s,
              descent_test=bool(descent_test),higher_approach=higher_approach,
              descent_scale=.2 if descent_test=="tight" else .3 if descent_test else 1.,
              desired_m=job.camera.cfg.desired,minimum_m=job.camera.cfg.minimum,
              speed_slew=config.slew,reset_generation_on_gap=True)))
        with (work/'sortie.jsonl').open('w') as log:
            sortie=runway_session.Sortie(job,pilot,link,log,integrated_session.Driver,integrated_session._write)
            try:
                sortie.execute()
            except Exception:
                print("Projected exclusions",[(s.velocity,s.outline.bounds)
                          for s in sortie.driver.planner.motion.shadows[:8]],flush=True)
                raise
            finally:
                print(job.status,flush=True)
                (work/'trace.json').write_text(json.dumps(job.trace))
                if job.camera.views:
                    (work/'views.json').write_text(json.dumps(job.camera.views,allow_nan=False))
                if job.camera.target is not None:
                    origin,velocity,height,epoch=job.camera.target
                    (work/'target.json').write_text(json.dumps(dict(origin_en_m=list(origin),
                        velocity_en_mps=list(velocity),alt_m=height,epoch_s=epoch,activated_s=link.activated)))
                if hasattr(job.camera,'lateral'):
                    (work/'lateral.json').write_text(json.dumps(job.camera.lateral))
                if vertical_test:
                    (work/'obstacles.json').write_text(json.dumps(job.camera.obstacles,indent=2))
            print('Result',job.status)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build',type=Path)
    descent=parser.add_mutually_exclusive_group()
    descent.add_argument('--tight-descent-test',action='store_true',help='Use 0.2 for the SIH low-height altitude time constant scale.')
    descent.add_argument('--descent-test',action='store_true',help='Use the SIH descent comparison fixture.')
    parser.add_argument('--weak-track',action='store_true',help='Add a brief ambiguous detection followed by a changing trajectory.')
    parser.add_argument('--higher-approach',action='store_true',help='Use a 34 m rather than 22 m SIH approach orbit with identical touchdown point and limits.')
    parser.add_argument('--precision',action='store_true',help='Test a terrain-relative final and bounded descent lead with the 34 m approach and 0.2 scale.')
    parser.add_argument('--wind',choices=('calm','head','cross','tail','gust'),
                        help='Run the 5.5 SIH wind and landing comparison. Directions refer to the eastbound final.')
    parser.add_argument('--flare-time',type=float,choices=(.3,.5,1.),
                        help='Simulator comparison only, seconds. Requires --wind.')
    parser.add_argument('--speed-weight',type=float,choices=(.4,1.),
                        help='SIH-only comparison of PX4 altitude and speed priority.')
    parser.add_argument('--slowdown-intervals',type=int,choices=(0,2,4),default=0,
                        help='SIH-only comparison. Zero keeps the unmodified station behavior.')
    parser.add_argument('--flare-height',type=float,choices=(.5,.6,.7,.75),default=.6)
    parser.add_argument('--flare-pitch',type=float,choices=(2.5,4.),default=4.)
    parser.add_argument('--sim-speed',type=float,choices=(1.,1.25,2.25,4.,6.,8.,12.,16.),default=1.25,
                        help='SIH wall-clock speed factor, independent of simulated airspeed.')
    scenario=parser.add_mutually_exclusive_group()
    scenario.add_argument('--vertical-test',action='store_true',help='Long weak-track flight with fixed low and high reflectors (default 120 s).')
    scenario.add_argument('--blocked-return',action='store_true',help='Search only, then remove forward coverage to test automatic Return (default 45 s).')
    parser.add_argument('--survey-seconds',type=float,help='Survey duration or time until coverage loss in the blocked-return test.')
    parser.add_argument('--instance',type=int,default=0,help='PX4 instance number for isolated local test runs.')
    args=parser.parse_args()
    if args.wind is None and (args.flare_time is not None or args.speed_weight is not None or args.slowdown_intervals):
        parser.error('Choose an SIH wind profile, including calm, for the flare and priority comparison.')
    if not 0<=args.instance<=99:
        parser.error('Choose an instance between 0 and 99.')
    if args.survey_seconds is None:
        args.survey_seconds=45. if args.blocked_return else 120. if args.vertical_test or args.wind else 12.
    if args.wind and not (args.vertical_test or args.blocked_return):
        args.weak_track=True
        if args.survey_seconds==12.:
            parser.error('Use the extended tracking exercise for the wind test.')
    dest=Path(tempfile.mkdtemp(dir='.',prefix='trial')).resolve()
    print(dest,flush=True)
    fly(args.build.resolve(),dest,"tight" if args.tight_descent_test else args.descent_test,
        args.weak_track,args.higher_approach,args.survey_seconds,
        vertical_test=args.vertical_test,blocked_return=args.blocked_return,instance=args.instance,precision=args.precision,
        wind=args.wind,flare_time=args.flare_time or .3,speed_weight=args.speed_weight or .4,
        slowdown_intervals=args.slowdown_intervals,flare_height=args.flare_height,
        flare_pitch=args.flare_pitch,sim_speed=args.sim_speed)
    from validate import inspect
    print(json.dumps(inspect(dest),indent=2))
