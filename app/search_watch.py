"""Experimental, pilot-authorized diversion on an already loaded search mission.

This session has its own MAVLink connection. It cannot arm, start Mission,
change speed, rewrite a mission or ingest image detections. Only a later
survey item can be selected. Pilot takeover and recovery are independent.
"""
from __future__ import annotations
from dataclasses import dataclass
import json
import math
from pathlib import Path
from queue import Queue,Empty
import threading
import time
from uuid import uuid4

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import survey_link, search_plan, diversion, obstacle_feed, area_guard, sensor_fit
else:
    import survey_link, search_plan, diversion, obstacle_feed, area_guard, sensor_fit


@dataclass(frozen=True)
class Permit:
    link_generation: int
    boundary: int
    sensor: int
    digest: str
    livox: int | None = None

class Watch:
    """Serial worker state. No requests are repeated automatically."""
    def __init__(self, link, feed, generated, path, limits, note, stopped, *, livox=None):
        self.link,self.feed,self.generated,self.path=link,feed,generated,Path(path)
        self.limits,self.note,self.stopped=limits,note,stopped
        self.authorization=self.pending=self.screen=None
        self.last_seq=self.rejoin=self.last_scan=None
        self.last_pos=self.last_att=None
        self.livox=livox
        self.progress=None
        self.message="Verify the loaded plan while disarmed."
        self.link.area_guard=area_guard.AreaGuard(self.path,limits.margin_m)
        if (self.link.area_guard.area!=generated.area or generated.margin_m!=limits.margin_m
                or generated.radius_m!=limits.radius_m):
            raise ValueError("Mismatch between planner and scanner settings.")
        if self.path.read_bytes()!=generated._output:
            raise ValueError("Select the original generated search file.")
        self.permanent=False
        self.link.mission_status_check=self._active

    def _active(self,message):
        # Some firmware versions omit optional fields. Contradictions with
        # Mission mode or the reviewed route always void authority.
        plan=self.link.plan
        return (message.mission_mode in (0,1)
                and message.mission_state in (0,c.MISSION_STATE_ACTIVE)
                and (not plan or message.total in (0,len(plan.legs)+1+3*bool(plan.landing))))

    def stop(self,why):
        self.authorization=None
        if self.pending:
            self.permanent=True
        self.pending=None
        self.message=why

    def inspect(self):
        if self.authorization is not None or self.permanent:
            raise ValueError("Disconnect before restarting a review.")
        self.screen=None
        plan=self.link.inspect(self.path)
        search_plan.verify_mission(plan,self.generated)
        if any(v!=0 for v in plan.acceptance_radii):
            raise ValueError("Unexpected waypoint acceptance radius on PX4.")
        self.screen=diversion.Screen(self.generated.area,plan.legs,self.limits)
        self.message="Route and onboard fence matched while disarmed. Pilot controls launch."
        self.note(self.message)
        return plan

    def _certificate(self,scan,skew_m):
        link=self.link
        return Permit(link._generation,link.area_guard.require(link),scan.generation,link.plan.signature,
                      self.livox.require(scan,skew_m,reviewing=self.authorization is None) if self.livox is not None else None)

    def _sample(self):
        if self.stopped():
            raise ValueError("Pilot stop, panel delay or disconnect.")
        link=self.link
        s,point=link._state("air")
        if not self._active(link.fresh("MISSION_CURRENT",1.5)):
            raise ValueError("Mission suspended, inactive or changed.")
        gps=link.fresh("GLOBAL_POSITION_INT",.35)
        pose=link.fresh("ATTITUDE",.35)
        hud=link.fresh("VFR_HUD",.65)
        scan=self.feed.snapshot()
        now=time.monotonic()
        if (not 0<=now-scan.received<=min(.35,self.limits.latency_s)
                or abs(link.seen["ATTITUDE"][0]-scan.received)>.22
                or abs(link.seen["GLOBAL_POSITION_INT"][0]-scan.received)>.22):
            raise ValueError("Scanner and aircraft data are stale or too far apart.")
        if abs(int(gps.time_boot_ms)-int(pose.time_boot_ms))>250:
            raise ValueError("Aircraft time mismatch.")
        # Receipt times alone cannot keep a frozen position or attitude alive.
        for key,stamp in [("last_pos",gps.time_boot_ms),("last_att",pose.time_boot_ms)]:
            last=getattr(self,key)
            if last is None or stamp>last[0]:
                setattr(self,key,(stamp,now))
            elif stamp<last[0] or now-last[1]>.35:
                raise ValueError("Aircraft data clock stopped or restarted.")
        if not all(math.isfinite(x) for x in (pose.roll,pose.pitch,pose.yaw,pose.yawspeed,
                                               hud.airspeed,hud.groundspeed,hud.climb)):
            raise ValueError("Aircraft state is incomplete.")
        low,_,high=link.plan.speeds
        if not low<hud.airspeed<high or not 0<hud.groundspeed<=self.limits.speed_limit_mps:
            raise ValueError("Airspeed or ground speed outside tested limits.")
        if abs(hud.groundspeed-math.hypot(gps.vx,gps.vy)/100.)>max(.5,.1*hud.groundspeed):
            raise ValueError("Ground speed readings disagree.")
        level=(abs(pose.roll)<math.radians(5) and abs(pose.pitch)<math.radians(8)
               and abs(pose.yawspeed)<math.radians(4) and abs(hud.climb)<1 and abs(gps.vz)<100)
        skew=max(abs(link.seen[k][0]-scan.received) for k in ("ATTITUDE","GLOBAL_POSITION_INT"))
        if not 0<math.hypot(gps.vx,gps.vy)/100<=self.limits.speed_limit_mps:
            raise ValueError("GPS ground speed outside tested limits.")
        if self.generated.area.clearance(point)<=self.limits.margin_m+skew*self.limits.speed_limit_mps:
            raise ValueError("Position inside the time-adjusted fence margin.")
        motion=diversion.Motion(s,point,gps.relative_alt/1000.,gps.vy/100.,gps.vx/100.,pose.yaw,
                                level,skew*self.limits.speed_limit_mps)
        return motion,scan,self._certificate(scan,motion.skew_m)

    def _assess(self,motion,scan):
        primary=self.screen.evaluate(motion,scan)
        if self.livox is None or primary.state=="pilot":
            return primary
        # The primary sweep must independently prove a forward threat
        # and a possible shortcut. Livox can only remove candidate space.
        restricted=self.livox.restrict(scan)
        result=self.screen.evaluate(motion,restricted)
        if primary.state=="monitor" and result.state!="monitor":
            return diversion.Decision("pilot","Livox and primary scan disagree on the flight path.")
        if primary.state=="divert" and result.state!="divert":
            return diversion.Decision("pilot","Livox returns block the alternate. Pilot control required.")
        return result

    def approve(self):
        if self.permanent or not self.screen or self.authorization:
            raise ValueError("Run a fresh disarmed review before approval.")
        initial,scan,token=self._sample()
        fit=sensor_fit.assess(self.generated,self.limits,scan.max_m)
        if not fit.eligible:
            raise ValueError("Primary scanner range or route geometry rules out all nominal diversions. "
                             +fit.message)
        self.note(f"Primary scanner reports {scan.max_m:g} m. {fit.eligible}/{fit.total} nominal "
                  "legs pass the range screen alone.")
        if not initial.level or initial.seq < 2:
            raise ValueError("Approve only on a level leg between survey waypoints.")
        if self._assess(initial,scan).state!="monitor":
            raise ValueError("Obstacle at approval. Pilot intervention required.")
        plan=self.link._download(self.path,"air",reviewed_origin=self.link.plan.origin)
        if plan.signature!=token.digest:
            raise ValueError("Stored mission, fence action or parameters changed.")
        search_plan.verify_mission(plan,self.generated)
        reported=scan.max_m
        current,scan,confirmed=self._sample()
        if scan.max_m!=reported:
            raise ValueError("Reported scanner range changed during review.")
        if (confirmed!=token or initial.seq!=current.seq or not current.level or
                self._assess(current,scan).state!="monitor"):
            raise ValueError("Conditions changed during review. Check before approving.")
        self.note("Pilot approved scan-based survey diversions after airborne mission readback.")
        self.last_seq=current.seq
        self.rejoin=self.last_scan=None
        self.ordinal=scan.ordinal
        self.authorization=confirmed
        self.message="Monitoring survey item "+str(current.seq)

    def _validate(self,motion,scan,token):
        if token!=self.authorization or self.authorization is None:
            raise ValueError("Approval lost after flight mode, health, fence or scanner change.")
        if not (1<=motion.seq<len(self.link.plan.legs)):
            raise ValueError("Search ended. Recovery is under pilot and PX4 control.")
        if scan.ordinal not in (self.ordinal,self.ordinal+1):
            raise ValueError("An obstacle sweep was missed. Check processing speed.")
        self.ordinal=scan.ordinal
        diversion._check(scan,self.limits)
        if not self.pending and motion.seq not in (self.last_seq,self.last_seq+1):
            raise ValueError("Unexpected mission sequence change.")

    def _request(self,choice,motion,scan):
        j=choice.destination
        link=self.link
        if not motion.seq<j<len(link.plan.legs)-2:
            raise ValueError("Only a later interior survey point can be selected.")
        link.area_guard.check_file()
        self.note(f"Proposal {motion.seq} to {j}, scanner sweep {scan.time_usec}.")
        # Drain buffered telemetry before committing. A busy link is a veto.
        for _ in range(3):
            if not link.port.in_waiting:
                break
            link.pump()
        current,new,token=self._sample()
        self._validate(current,new,token)
        if current.seq!=motion.seq or link.port.in_waiting:
            raise ValueError("Mission or telemetry changed while selecting an alternate.")
        result=self._assess(current,new)
        if result.state!="divert" or result.destination!=j:
            raise ValueError("The scan no longer supports this alternate.")
        livox_frame=self.livox.reading.ordinal if self.livox is not None else None
        final=self.feed.snapshot()
        if (final.time_usec!=new.time_usec or final.generation!=token.sensor or self.stopped()
                or time.monotonic()-final.received>min(.35,self.limits.latency_s)
                or link.port.in_waiting or link._generation!=token.link_generation):
            raise ValueError("New data or pilot stop before sending. Alternate cancelled.")
        link.area_guard.require(link,token.boundary)
        # MISSION_SET_CURRENT selects an item already on PX4. It does not
        # upload a new waypoint. Its effect must be checked via MISSION_CURRENT.
        self.pending=(motion.seq,j,link.counter,new.received)
        def veto(packet):
            recent=self.feed.snapshot()
            if self.livox is not None and (self.livox.require(recent,current.skew_m)!=token.livox
                                            or self.livox.reading.ordinal!=livox_frame):
                raise ValueError("Livox changed at final transmission check.")
            if (self.stopped() or self.authorization!=token or recent.generation!=token.sensor or
                    recent.time_usec!=final.time_usec or packet.seq!=j
                    or link._generation!=token.link_generation or link.port.in_waiting
                    or link._state("air")[0]!=motion.seq
                    or time.monotonic()-recent.received>min(.35,self.limits.latency_s)):
                raise ValueError("Diversion cancelled at final transmission check.")
            link.area_guard.require(link,token.boundary)
        link.diversion_veto=veto
        try:
            link._send(c.MAVLink_mission_set_current_message(link.system,1,j))
        finally:
            link.diversion_veto=None
        self.message=f"Requested rejoin at item {j}. Verify PX4 and aircraft response."
        self.note(self.message)

    def _distance(self,motion):
        pos=self.generated.area._project(motion.position,"Aircraft")
        return math.dist(pos,self.screen.xy[motion.seq])

    def _progress(self,motion):
        # A telemetry index alone doesn't demonstrate that the aircraft
        # is closing on the requested item. This is only a stall alarm.
        best,when=self.progress
        current=self._distance(motion)
        now=time.monotonic()
        if current>best+self.limits.margin_m or now-when>max(1.,self.limits.latency_s):
            raise ValueError("No timely progress towards the reported waypoint. Check aircraft track.")
        if current<=best-.5:
            self.progress=(current,now)

    def tick(self):
        if self.authorization is None:
            return
        try:
            motion,scan,token=self._sample()
            self._validate(motion,scan,token)
            if (self.pending or self.rejoin==motion.seq) and self.screen.critical(motion,scan):
                raise ValueError("Insufficient clearance or height change during diversion.")
            if self.pending:
                previous,target,counter,when=self.pending
                if time.monotonic()-when>min(2.5,self.limits.latency_s):
                    raise ValueError("No matching PX4 mission item in time. Outcome unknown.")
                if motion.seq==target and self.link.seen["MISSION_CURRENT"][1]>counter:
                    self.pending=None
                    self.rejoin=self.last_seq=target
                    self.progress=(self._distance(motion),time.monotonic())
                    self.message=f"PX4 reports item {target}. Pilot monitor the actual turn."
                    self.note(self.message)
                elif motion.seq!=previous:
                    raise ValueError("PX4 reported an unexpected item after request.")
                return
            self.last_seq=motion.seq
            if self.rejoin is not None:
                if motion.seq==self.rejoin:
                    self.message=f"Rejoining at {self.rejoin}. No further diversion on this leg. Pilot monitor."
                    self._progress(motion)
                    if motion.level:
                        reading=self._assess(motion,scan)
                        if reading.state!="monitor":
                            raise ValueError("Obstruction during rejoin. No further shortcut on this leg.")
                    return
                self.rejoin=None
            # Recheck pose and speed on every tick, even between sweeps.
            choice=self._assess(motion,scan)
            if choice.state=="divert" and self.last_scan==scan.time_usec:
                raise ValueError("New threat from a change of heading between sweeps.")
            self.last_scan=scan.time_usec
            if choice.state=="pilot":
                raise ValueError(choice.reason)
            if choice.state=="divert":
                self._request(choice,motion,scan)
            else:
                self.message=(f"Item {motion.seq}  •  "+(choice.reason if motion.level else
                              "Turning or changing height. No diversion authority."))
        except Exception as exc:
            self.stop("PILOT TAKE OVER • "+str(exc))
            self.note(self.message)


class Session:
    """One PX4 port, one dedicated scanner port, thread-safe stop and event log."""
    def __init__(self, device, system, scanner, generated, path, limits, output, *, livox=None):
        if (not device or not scanner or device==scanner or not Path(output).is_dir()
                or not str(output).strip()):
            raise ValueError("Choose different aircraft and scanner ports and an existing log folder.")
        self.device,self.system=device,system
        self.generated,self.path,self.limits=generated,path,limits
        self.feed=obstacle_feed.Feed(scanner)
        self.livox=livox
        self.output=Path(output)/("search_"+uuid4().hex[:12]+".jsonl")
        self.cancel=threading.Event()
        self.block=threading.Event()
        self.jobs=Queue(1)
        self.events=Queue()
        self.panel_seen=time.monotonic()
        self.worker=threading.Thread(target=self._run,daemon=True)
        self.watch=None
        self.epoch=0

    def stop(self):
        self.block.set()
        self.epoch+=1

    def close(self):
        self.stop()
        self.cancel.set()

    def submit(self,job):
        if job not in ("inspect","approve"):
            raise ValueError("Invalid request.")
        self.jobs.put_nowait((job,self.epoch))

    def _run(self):
        try:
            import serial
            with self.output.open("x", encoding="utf-8") as log, serial.Serial(
                    self.device,115200,timeout=.018,write_timeout=.18) as port:
                def note(text):
                    log.write(json.dumps({"monotonic_s":time.monotonic(),"message":text})+"\n")
                    log.flush()
                    self.events.put(("note",text))
                def stopped():
                    return self.cancel.is_set() or self.block.is_set() or time.monotonic()-self.panel_seen>.55
                port.reset_input_buffer()
                if self.livox is not None:
                    self.livox.start()
                    note(f"Livox veto enabled within {self.livox.radius_m:g} m. Independent primary scan required.")
                self.feed.start()
                link=survey_link.Link(port,self.system,self.cancel)
                watch=self.watch=Watch(link,self.feed,self.generated,self.path,self.limits,note,stopped,livox=self.livox)
                deadline=0
                while not self.cancel.is_set():
                    link.pump()
                    if self.block.is_set() and watch.authorization:
                        watch.stop("Pilot stop. PX4 can still fly the current mission and last requested turn.")
                        note(watch.message)
                    try:
                        job,epoch=self.jobs.get_nowait()
                    except Empty:
                        pass
                    else:
                        try:
                            if watch.authorization:
                                raise ValueError("Stop diversions before a new review.")
                            if job=="approve":
                                self.block.clear()
                                if self.epoch!=epoch:
                                    self.block.set()
                                    raise ValueError("Cancelled by pilot.")
                                watch.approve()
                            else:
                                watch.inspect()
                        except Exception as exc:
                            watch.stop("No authorization • "+str(exc))
                            note(watch.message)
                        finally:
                            self.events.put(("done",job))
                    watch.tick()
                    if time.monotonic()>deadline:
                        try:
                            sweep=self.feed.snapshot()
                            quality="360° received" if None not in sweep.ranges else "Unknown sectors"
                        except ValueError as exc:
                            quality=str(exc)
                        if self.livox is not None:
                            try:
                                self.livox.feed.snapshot()
                                quality+=" • Livox connected"
                            except ValueError as exc:
                                quality+=" • "+str(exc)
                        try:
                            s=link.fresh("MISSION_CURRENT").seq
                        except ValueError:
                            s="?"
                        self.events.put(("state",(watch.message,quality,s,watch.authorization is not None,
                                                  watch.screen is not None and not watch.permanent)))
                        deadline=time.monotonic()+.2
        except Exception as exc:
            if not self.cancel.is_set():
                self.events.put(("fatal","Check aircraft independently. "+str(exc)))
        finally:
            self.cancel.set()
            if self.livox is not None:
                self.livox.close()
            self.feed.close()
            self.events.put(("closed",None))
