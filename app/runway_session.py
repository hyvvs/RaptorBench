"""One Start, one PX4 mission, one external survey, one onboard recovery.

No retries, no pilot-mode recapture and no rearming. The mode process
is expected to go away when PX4 leaves survey on the recovery request.
"""
from dataclasses import asdict
import math
import time


if __package__:
    from . import local_guidance, route_recovery
    from .approach_watch import ApproachWatch
    from .integrated_session import NoSurveyCoverage
else:
    import local_guidance, route_recovery
    from approach_watch import ApproachWatch
    from integrated_session import NoSurveyCoverage


class Sortie:
    def __init__(self, run, pilot, channel, log, driver, write_event):
        self.run, self.pilot, self.channel = run, pilot, channel
        self.site = run.automatic
        self.driver = driver(pilot,channel,run.scanner,run.camera,run.config,run._guard,log,
                             return_margin=pilot.plan.reserve_m)
        self.event = lambda **data: write_event(log,**data)

    def inputs(self):
        self.run._guard()
        self.channel.poll()
        self.run.camera.snapshot()
        self.run.scanner.snapshot()

    def execute(self):
        p, r = self.pilot, self.run
        self.event(phase="HAND LAUNCH REVIEW" if p.hand else "RUNWAY REVIEW",
                   site=asdict(self.site),plan=asdict(p.plan),
                   px4_plan_ids=p.ids,px4_parameters=p.params)
        # Keep the display live and the launch cancellable while checking
        # the stationary aircraft. Never count down a second time.
        end = time.monotonic()+5.
        while time.monotonic() < end:
            p.pump()
            self.inputs()
            p._ground()
            seconds = max(1,math.ceil(end-time.monotonic()))
            if p.hand:
                r.status = f"ARM LAUNCH DETECTION in {seconds} s. Keep still. Stop to cancel."
            else:
                r.status = f"ARM AND TAKE OFF in {seconds} s. Stop to cancel."
        r.status = ("Arming requested. Treat the propeller as live." if p.hand else
                    "Requesting arming and runway takeoff. Pilot monitor PX4.")
        p.launch(self.inputs)
        self.event(phase="MISSION START REQUESTED")
        self.launch_deadline = time.monotonic()+self.site.launch_timeout_s
        stable_since = None
        while True:
            p.pump()
            self.inputs()
            now = time.monotonic()
            if now > self.launch_deadline:
                raise TimeoutError("Launch or arrival at the survey hold timed out.")
            if now > p.deadline + 1 and not p.armed:
                raise ValueError("Missing armed Mission confirmation.")
            if p.hand:
                for state,stamp,sequence in p.hand.events:
                    self.event(phase="LAUNCH EVENT",detector=state,boot_ms=stamp,sequence=sequence)
                p.hand.events.clear()
                if p.hand.disarmed_before_flight:
                    self.event(phase="DISARMED BEFORE CONFIRMED FLIGHT")
                    r.status = p.hand.note(p)
                    return
            if p.at_anchor():
                stable_since = now if stable_since is None else stable_since
                if now-stable_since >= 1.:
                    break
            else:
                stable_since = None
            if p.hand:
                r.status = p.hand.note(p)
            elif p.armed:
                r.status = "PX4 Mission · Climbing to survey hold" if p.in_air else "PX4 armed · Runway takeoff"
        r.status = "PX4 survey hold · Rechecking the uploaded plan and fence."
        self.event(phase="HOLD")
        if p.return_due:
            return self.return_to_site("Battery return threshold at hold")
        proof = p.prepare()
        self.event(phase="AIRBORNE REVIEW",review=proof)
        if not p.at_anchor():
            raise ValueError("Aircraft left the verified survey hold.")
        self.survey()

    def survey(self):
        p, r, channel = self.pilot, self.run, self.channel
        entry = None
        while True:
            r._guard()
            p.pump()
            channel.poll()
            now = time.monotonic()
            if entry is None and now>self.launch_deadline:
                raise TimeoutError("External survey mode unavailable before the launch deadline.")
            if entry is not None and not p.confirmed() and now-entry>3.:
                raise TimeoutError("Missing survey mode confirmation. Verify PX4 independently.")
            if p.confirmed():
                if r.finish_requested.is_set():
                    return self.return_to_site("Finish and land")
                if p.battery():
                    return self.return_to_site("Return battery threshold or recovery budget")
                if now-channel.activated >= r.config.duration_s:
                    return self.return_to_site("Survey complete")
            elif entry is None and p.battery():
                return self.return_to_site("Return battery threshold before survey")
            if entry is None and channel.active:
                raise ValueError("Unexpected activation before survey entry request.")
            try:
                cmd = self.driver.tick()
            except NoSurveyCoverage:
                if entry is not None or channel.seq or self.driver.planner.contacts:
                    raise
                # PX4 still owns the stable hold. Use the reviewed mission
                # recovery without issuing any survey guidance.
                return self.return_to_site("Survey skipped due to missing Livox coverage at hold")
            except local_guidance.NoLocalRoute as exc:
                # Never turn a transition, override or generic planner error
                # into a recovery request. No stale guidance is repeated.
                active = entry is not None
                if active and not p.confirmed():
                    raise
                if not active and (channel.active or not p.at_anchor()):
                    raise
                return self.blocked_route(exc, active)
            if cmd is None:
                continue
            if p.confirmed():
                if not r.can_finish.is_set() and not r.finish_requested.is_set():
                    self.event(phase="SURVEY CONFIRMED", mode=channel.mode_id)
                    r.can_finish.set()
                remaining = max(0,math.ceil(r.config.duration_s-(time.monotonic()-channel.activated)))
                bird = "" if cmd.distance is None else f" · Bird {cmd.distance:.1f} m · Goal {r.camera.cfg.desired:g} m"
                budget=getattr(getattr(p,"budget",None),"report",{})
                left=budget.get("survey_budget_s")
                if left is not None:
                    bird+=f" · Energy budget {int(left)} s"
                vertical = getattr(self.driver.planner,"feedback",{}).get("vertical_action")
                if vertical:
                    bird+=f" · {vertical} to {cmd.altitude:.1f} m AMSL"
                if cmd.state=="LOST":
                    bird+=" · Visual lost, screening last position"
                r.status = f"{cmd.state} · {cmd.eas:.1f} m/s EAS{bird} · Returning in {remaining} s"
            elif entry is None and channel.state == "READY":
                p.enter(self.inputs)
                entry = time.monotonic()
                self.event(phase="SURVEY REQUESTED",mode=channel.mode_id)
                r.status = "Waiting for PX4 to confirm survey control."
            elif entry is None:
                r.status = "PX4 survey hold · Checking live guidance, RC and mode availability."

    def blocked_route(self, failure, active):
        p, r, channel = self.pilot, self.run, self.channel
        route_recovery.screen(self.driver.planner, p.plan, failure)
        def recheck():
            r._guard()
            channel.poll()
            if channel.active != active or (active and not p.confirmed()):
                raise ValueError("Survey authority changed before automatic Return.")
            latest = p.snapshot(channel.mode_id, active)
            raw = r.scanner.snapshot()
            camera = r.camera.snapshot()
            route_recovery.recheck(failure, p, latest, camera, raw, time.monotonic())
        where = "during survey" if active else "at hold"
        return self.return_to_site("No local route " + where, recheck)

    def return_to_site(self,reason,guard=None):
        p, r = self.pilot, self.run
        r.can_finish.clear()
        p.recover(self.inputs if guard is None else guard)
        start = time.monotonic()
        r.status = "Return requested. Waiting for PX4 confirmation."
        self.event(phase="RETURN REQUESTED",reason=reason,energy=getattr(getattr(p,"budget",None),"report",None))
        confirmed = False
        watch = ApproachWatch() if p.hand else None
        while True:
            # From the request onward this is a passive monitor. The ROS
            # mode is inactive and PX4 owns the approach, flare and disarm.
            if r.cancel.is_set() or time.monotonic()-r.heartbeat>.65:
                raise InterruptedError("Landing monitor stopped. Check PX4 independently.")
            p.pump()
            elapsed = time.monotonic()-start
            if p.landed():
                gps = p.link.seen["GLOBAL_POSITION_INT"][2]
                self.event(phase="LANDED AND DISARMED",latitude=gps.lat/1e7,longitude=gps.lon/1e7,
                           altitude_amsl_m=gps.alt/1000,boot_ms=gps.time_boot_ms,
                           **({"approach_review":watch.summary()} if watch else {}))
                place = "Landing patch arrival" if p.hand else "Runway landing"
                outcome = place + " and disarm confirmed by PX4 telemetry. " + reason + "."
                r.status = watch.message(outcome,finished=True) if watch else outcome
                return
            if p.returning and p.pending is None:
                if not confirmed:
                    self.event(phase="RETURN CONFIRMED")
                    confirmed = True
                if watch:
                    alert = watch.observe(p,time.monotonic())
                    if alert:
                        try:
                            self.event(approach_alert=alert)
                        except OSError:
                            # Keep the passive landing monitor active on a logging fault.
                            pass
                    r.status = watch.message("PX4 Return · Monitoring belly approach, stop on the patch and disarm.")
                else:
                    r.status = "PX4 Return · Monitoring approach, touchdown and automatic disarm."
            elif elapsed > 3.:
                raise TimeoutError("PX4 Return not confirmed.")
            if elapsed > self.site.recovery_timeout_s:
                raise TimeoutError("Landing and disarm unconfirmed. Verify the aircraft independently.")
