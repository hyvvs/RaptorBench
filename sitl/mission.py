"""Private, headless PX4 SITL regression. No serial or remote aircraft option."""
from contextlib import contextmanager
import argparse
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
        self.paced=False
        self.progress=wall.monotonic()
    def monotonic_ns(self):
        stamp,=struct.unpack('=Q',os.pread(self.fd,8,0))
        if stamp<self.last: raise RuntimeError("PX4 simulation clock reversed")
        if stamp>self.last:
            self.last,self.progress=stamp,wall.monotonic()
        if wall.monotonic()-self.progress>15: raise TimeoutError("PX4 simulation stopped")
        if not self.paced:
            os.pwrite(self.fd,struct.pack("=Q",stamp),8)
        return stamp
    def monotonic(self):
        return self.monotonic_ns()/1e9

time=wall

@contextmanager
def clock():
    # Keep the host process clock unchanged. Override the time dependency
    # only in this test's imported controller modules, restoring it on exit.
    with ExitStack() as stack:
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
        os.pwrite(time.fd,struct.pack("=Q",time.monotonic_ns()),8)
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
def simulator(build,work,descent_test=False):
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
                 [('HEARTBEAT',2),('GLOBAL_POSITION_INT',30),('ATTITUDE',30),('VFR_HUD',10),('SYS_STATUS',3),
                  ('EXTENDED_SYS_STATE',5),('HOME_POSITION',2),('BATTERY_STATUS',3)]))
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    env={k:v for k,v in os.environ.items() if not k.startswith(('PX4_', 'RAPTOR_', 'SIH_'))}
    env.update(PX4_SIM_MODEL='sihsim_airplane',PX4_SIMULATOR='sihsim',RAPTOR_SIH_FD=str(child.fileno()),
               RAPTOR_SIM_CLOCK=str(time.fd),PX4_SIM_SPEED_FACTOR='1.25' if descent_test else '0.95',
               PX4_HOME_LAT=str(LAT),PX4_HOME_LON=str(LON),PX4_HOME_ALT=str(ALT))
    env.update({'PX4_PARAM_'+k:str(v) for k,v in params.items()})
    with child,(work/'px4.log').open('w') as log:
        proc=subprocess.Popen([str(binary),'-s','init.sh','-w',str(work)],stdin=subprocess.PIPE,cwd=work,env=env,stdout=log,
                              stderr=subprocess.STDOUT,pass_fds=(child.fileno(),time.fd),start_new_session=True)
    commands += (etc/'init.d-posix/px4-rc.mavlink').read_text().splitlines()
    commands += ['logger start -b 800 -p ekf2_timestamps', 'mavlink boot_complete']
    proc.stdin.write(('\n'.join(commands)+'\n').encode())
    proc.stdin.flush()
    port.child=proc
    link=px4_bridge.Channel(parent,runway=True)
    try:
        until=time.monotonic()+30.
        while not link.mode_id:
            if time.monotonic()>until or proc.poll() is not None: raise TimeoutError('No SIH fixture')
            link.poll()
            wall.sleep(.025)
        # Mode registration can precede MAVLink start. Observe the actual child first.
        while not port.in_waiting:
            if time.monotonic()>until: raise TimeoutError('No simulated MAVLink')
            link.poll()
            wall.sleep(.01)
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
    def __init__(self,pilot,channel):
        self.pilot,self.channel=pilot,channel
        self.cfg=NS(selection=NS(digest='f'*64,class_id=1,label='synthetic bird'),desired=55.,minimum=12.)
        self.weak_track=False
        self.generation=1
        self.frame=0
        self.target=self.obstacle=None
        self.last=0.
        angles=np.radians(np.arange(0.,360.,1.25)+.625)
        a,z=np.meshgrid(angles,np.arange(-.50,.501,.025))
        self.returns=np.column_stack([np.cos(a).ravel(),np.sin(a).ravel(),z.ravel()])*57.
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
        if self.weak_track and 2.2<=elapsed<2.55:
            self.generation+=1
        base=(self.frame,now,'searching',self.generation,'f'*64,1,'synthetic bird')
        self.image=bird_stream.Sample(*base)
        points=self.returns
        if elapsed>=1.:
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
                delta+=np.array([velocity[1],-velocity[0]])*.012*turn*turn
                height+=.7*math.sin(1.4*turn)
            vector=np.array([delta@direction,delta@right,p.alt-height])@rotate(roll,pitch)
            xyz=tuple(map(float,vector))
            dist=math.dist(xyz,(0,0,0))
            if xyz[0]>0 and abs(xyz[1]/xyz[0])<.7 and abs(xyz[2]/xyz[0])<.55:
                self.image=bird_stream.Sample(*base[:2],'tracking',*base[3:],(1,1),
                    tuple(a/dist for a in xyz),xyz,dist,dist-.7,dist+.7,.96,encounter=1)
            if self.weak_track and 2.2<=elapsed<2.55:
                # The camera is still publishing, but cannot distinguish two
                # birds. No synthetic range or direction during this interval.
                self.image=bird_stream.Sample(*base[:2],"ambiguous",*base[3:])
            if elapsed>=5.:
                if self.obstacle is None:
                    course=np.array([p.east_mps,p.north_mps])
                    course/=np.linalg.norm(course)
                    self.obstacle=pos+36*course+10*np.array([course[1],-course[0]])
                # Echo at the sweep midpoint, transformed into the estimated
                # aircraft body frame for this idealized sensor.
                away=self.obstacle-pos+.049*np.array([p.east_mps,p.north_mps])
                points=np.vstack([self.returns,[away@direction,away@right,0.]])
        flu=(points@rotate(roll,pitch))*[1.,-1.,-1.]
        self.cloud=livox_input.Cloud(flu,np.zeros(len(flu),np.uint8),now,self.frame*100_000_000,.098,self.frame,0)

    def scan(self):
        self.update()
        return self.cloud

    def snapshot(self):
        return self.image

class Exercise:
    def __init__(self,pilot,link,site,config):
        self.cancel=threading.Event()
        self.finish_requested=threading.Event()
        self.can_finish=threading.Event()
        self.automatic,self.config=site,config
        self.status=''
        self.pilot=pilot
        self.camera=Synthetic(pilot,link)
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

def fly(build,work,descent_test=False,weak_track=False,higher_approach=False):
    p=work/'fixture.plan'
    doc,site,config=plan(higher_approach),profile(),limits()
    p.write_text(json.dumps(doc))
    field_plan.load(p,field_area.load_area(p),config,site)
    with clock(),simulator(build,work,descent_test) as (port,link):
        port.upload(doc)
        pilot=runway_link.AutomaticPilot(port,1,threading.Event(),p,config,site,link)
        until=time.monotonic()+35
        while link.vehicle!='GROUND' or time.monotonic()<until-32:
            pilot.pump()
            link.poll()
            if time.monotonic()>until: raise TimeoutError("PX4 flight checks")
        print(pilot.inspect(),flush=True)
        job=Exercise(pilot,link,site,config)
        job.camera.weak_track=weak_track
        (work/'scenario.json').write_text(json.dumps(dict(version='5.0',weak_track=weak_track,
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
            print('Result',job.status)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build',type=Path)
    descent=parser.add_mutually_exclusive_group()
    descent.add_argument('--tight-descent-test',action='store_true',help='Use 0.2 for the SIH low-height altitude time constant scale.')
    descent.add_argument('--descent-test',action='store_true',help='Use the SIH descent comparison fixture.')
    parser.add_argument('--weak-track',action='store_true',help='Add a brief ambiguous detection followed by a changing trajectory.')
    parser.add_argument('--higher-approach',action='store_true',help='Use a 34 m rather than 22 m SIH approach orbit with identical touchdown point and limits.')
    args=parser.parse_args()
    dest=Path(tempfile.mkdtemp(dir='.',prefix='trial')).resolve()
    print(dest,flush=True)
    fly(args.build.resolve(),dest,"tight" if args.tight_descent_test else args.descent_test,
        args.weak_track,args.higher_approach)
    from validate import inspect
    print(json.dumps(inspect(dest),indent=2))
