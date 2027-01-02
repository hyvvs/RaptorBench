"""One integrated survey, with a dedicated MAVLink input and ROS 2 mode output.

An optional automatic session can arm, launch, enter survey and request
recovery. Pilot-selected sessions retain the separate read-only serial link.
"""
from __future__ import annotations

from contextlib import ExitStack
from dataclasses import asdict
import json
import math
from pathlib import Path
import threading
import time
from time import sleep as _yield_reader

import serial

if __package__:
    from . import flight_health, bird_stream, flight_input, horizon_scan, livox_input, local_guidance, px4_bridge
else:
    import flight_health, bird_stream, flight_input, horizon_scan, livox_input, local_guidance, px4_bridge


POSE_WAIT_S = .050


def _write(log, **event):
    log.write(json.dumps(dict(monotonic_s=time.monotonic(), **event), allow_nan=False) + "\n")
    log.flush()


def _same_view(first, current):
    return (first.state, first.generation, first.identity, first.digest, first.class_id, first.label,
            first.encounter) == (current.state, current.generation, current.identity, current.digest,
                                 current.class_id, current.label, current.encounter)


class NoSurveyCoverage(ValueError):
    """No rays support starting a survey from the PX4 hold."""


class Driver:
    """One bounded planning step per complete new sweep. No blind timer sends."""
    def __init__(self, pilot, channel, scanner, camera, limits, guard, log, *, return_margin=None):
        self.pilot, self.channel, self.scanner, self.camera = pilot, channel, scanner, camera
        self.limits, self.guard, self.log = limits, guard, log
        self.automatic = return_margin is not None
        self.planner = local_guidance.Planner(pilot.area, limits, camera.cfg, return_margin=return_margin)
        self.cloud = self.sent = None
        self._hold_sync = None
        self.watch = flight_health.LinkWatch(flight_input._TIMES)

    def _live(self):
        self.guard()
        channel = self.channel
        if not channel.fence_health():
            raise ValueError("PX4 has no current fence status.")
        if not self.automatic and channel.active and time.monotonic()-channel.activated >= self.limits.duration_s:
            raise ValueError("Study time limit reached. Pilot take over.")

    def _aligned_pose(self, mid, camera):
        """Bound the wait for telemetry newer than the two alignment cutoffs.

        A sweep can arrive between position and attitude updates. Keep the
        original sweep and frame. No planner state or request is produced
        while waiting, and a delayed reader cannot extend either deadline.
        """
        channel = self.channel
        p = self.pilot.snapshot(channel.mode_id, channel.active)
        def late():
            return (mid-p.stamp > .15 or
                    (camera.state == "tracking" and camera.capture_s-p.stamp > .16))
        if not late():
            return p, 0.
        # Compare ticks in the same integer timebase as the pre-send
        # review. A 50 ms interval can round above .050 in float seconds.
        start = last = round(time.monotonic()*1e9)
        limit = round(POSE_WAIT_S*1e9)
        attempts = 0
        for _ in range(32):
            self._live()
            before = round(time.monotonic()*1e9)
            if not last <= before < start+limit:
                break
            previous = p.stamp
            attempts += 1
            self.pilot.pump()
            self._live()
            p = self.pilot.snapshot(channel.mode_id, channel.active)
            last = round(time.monotonic()*1e9)
            if not before <= last <= start+limit:
                break
            if not late():
                return p, (last-start)/1e9
            # Only top up an empty nonblocking read. A blocking read has
            # already yielded, and another sleep wastes the next packet.
            pause = min(1_500_000-(last-before), start+limit-last)
            if p.stamp == previous and attempts < 32 and pause > 0:
                _yield_reader(pause/1e9)
        raise ValueError("PX4 pose did not catch up with the scan and camera in time. "
                         f"{attempts} reads, elapsed {(round(time.monotonic()*1e9)-start)/1e6:.2f} ms, "
                         f"sweep minus pose {(mid-p.stamp)*1000:.2f} ms, "
                         f"frame minus pose {(camera.capture_s-p.stamp)*1000:.2f} ms.")

    def _empty_view(self, sample):
        return (sample.state == "searching" and
                (sample.digest, sample.class_id, sample.label) == self.planner.track.selection and
                all(value is None for value in (sample.near_m, sample.range_m, sample.far_m,
                    sample.identity, sample.ray_frd, sample.xyz_frd, sample.encounter)))

    def _verify_hold_sync(self):
        start, previous = self._hold_sync
        if self.channel.active or self.channel.seq or not self.pilot.at_anchor():
            raise ValueError("Left the verified hold during initial scan alignment.")
        current = self.camera.snapshot()
        now = time.monotonic()
        if not (0 <= now-start <= POSE_WAIT_S and 0 <= now-current.capture_s <= .35
                and self._empty_view(current) and _same_view(previous, current)
                and (current is previous or
                     current.frame > previous.frame and current.capture_s > previous.capture_s)):
            raise ValueError("Initial scan alignment timed out or camera changed at hold.")
        self._hold_sync = start, current

    def tick(self):
        self._live()
        c, l = self.channel, self.limits
        raw = self.scanner.snapshot()
        horizon_scan.continuity(self.cloud, raw)
        first = self.cloud is None
        if self._hold_sync is not None:
            self._verify_hold_sync()
        if raw is self.cloud:
            return None
        if self.planner.last_t == time.monotonic():
            # A newer sweep arrived while the previous plan was being
            # checked. Leave it unconsumed until a positive control tick.
            # The next read must still pass continuity and all age checks.
            return None
        self.cloud = raw
        mid = raw.received - raw.delivery_s - raw.span_s/2
        camera = self.camera.snapshot()
        now = time.monotonic()
        if not (raw.received <= now and 0 <= now-camera.capture_s <= .35):
            raise ValueError("Invalid scan clock or stale camera frame.")
        p, alignment_wait = self._aligned_pose(mid, camera)
        skew = p.stamp-mid
        may_wait = (skew > .15 and first and self.automatic and not c.active and not c.seq
                    and self.sent is None and self.planner.last_t is None and not self.planner.contacts
                    and self._empty_view(camera))
        if abs(skew) > .15 and not may_wait:
            raise ValueError(f"Livox and aircraft timing disagree. Pose minus sweep {skew*1000:.2f} ms.")
        scan = horizon_scan.evidence(raw, roll=p.roll, pitch=p.pitch, now=time.monotonic(),
                                     max_m=l.scan_range_m, half_height_m=l.half_height_m,
                                     cell_m=l.cell_m, uncertainty_m=l.uncertainty_m, start_m=l.mapped_m)
        if may_wait:
            # The first snapshot may predate the airborne review. Use its
            # geometry only as a veto, never as clearance for a command.
            # Keep raw as the continuity baseline for exactly one successor.
            if (not scan.known or len(horizon_scan.occupied(scan)) or
                    not 0 <= time.monotonic()-min(mid-raw.span_s/2, camera.capture_s)
                    <= min(.35, l.response_s)):
                raise ValueError(f"Livox and aircraft timing disagree. Pose minus sweep {skew*1000:.2f} ms.")
            self._hold_sync = now, camera
            self._verify_hold_sync()
            _write(self.log, hold_sync="Awaiting first aligned Livox sweep", sweep=raw.ordinal,
                   scan_mid_s=mid, pose_stamp_s=p.stamp, capture_s=camera.capture_s,
                   sampled_sectors=scan.known, nearest_m=scan.nearest_m)
            return None
        self._hold_sync = None
        if (self.automatic and not c.active and not scan.known and
                (scan.nearest_m is None or scan.nearest_m > l.scan_range_m)):
            raise NoSurveyCoverage("No supported scan sectors at survey hold.")
        # No pending setpoint has been flown while priming. Start each
        # preview from measured airspeed/height. Only a transmitted solution
        # may be the previous command for active slew limiting.
        self.planner.last = self.sent if c.active else None
        blocked = None
        try:
            cmd = self.planner.step(p, scan, camera, time.monotonic())
        except ValueError as exc:
            # Keep the rejected sweep for diagnosis. No sequence number or
            # ACTIVE marker, since the planner transmitted no request.
            diagnostic = {}
            if isinstance(exc, local_guidance.NoLocalRoute):
                diagnostic['route_review'] = dict(self.planner.feedback)
            _write(self.log, rejected=str(exc), sweep=raw.ordinal, scan_mid_s=mid, **diagnostic,
                   pose=asdict(p), vision=camera.state, capture_s=camera.capture_s,
                   alignment_wait_s=alignment_wait, sampled_sectors=scan.known,
                   nearest_m=scan.nearest_m,
                   environment=horizon_scan.log_fields(scan,l.horizon_m,l.half_height_m))
            if not isinstance(exc, local_guidance.NoLocalRoute):
                raise
            blocked = exc
        self._live()
        latest = self.pilot.check(c.mode_id, c.active)
        # Discard work superseded by newer evidence. Never silently skip an
        # intervening cloud. The planner already retained this one's contacts.
        if self.scanner.snapshot() is not raw:
            return None
        current = self.camera.snapshot()
        if not _same_view(camera, current):
            return None
        if (current.near_m is not None and current.near_m <= self.camera.cfg.minimum):
            raise ValueError("Bird inside the selected minimum distance.")
        if (current is not camera and camera.state == "tracking" and
                (current.near_m < camera.near_m - l.margin_m or
                 current.near_m < self.camera.cfg.desired <= camera.near_m)):
            return None
        # Compare the motion since planning to the configured clearances.
        if (math.hypot(latest.east-p.east, latest.north-p.north) > l.margin_m
                or abs(p.alt-latest.alt) > l.half_height_m/2
                or abs(local_guidance.wrap(latest.yaw-p.yaw))*l.horizon_m > l.margin_m
                or max(abs(latest.roll-p.roll), abs(latest.pitch-p.pitch))*l.horizon_m > l.half_height_m):
            raise ValueError("Aircraft moved outside the checked corridor during planning.")
        self._live()
        oldest = min(p.stamp, mid-raw.span_s/2, camera.capture_s)
        if not 0 <= time.monotonic()-oldest <= min(.35, l.response_s):
            raise ValueError("Sensor evidence expired before guidance transmission.")
        if blocked is not None:
            blocked.scan, blocked.pose = scan, p
            blocked.camera, blocked.cloud = camera, raw
            raise blocked
        try:
            self.watch.check(self.pilot, c, time.monotonic(), oldest, l.response_s)
        except ValueError:
            _write(self.log, watchdog_fault=self.watch.report, sweep=raw.ordinal)
            raise
        c.send(cmd)
        self.sent = cmd
        _write(self.log, seq=c.seq, bridge=c.state, mode=c.mode_id, sent_s=c.sent,
               frame=camera.frame, capture_s=camera.capture_s, generation=camera.generation,
               vision=camera.state, encounter=camera.encounter, pose=asdict(p), sweep=raw.ordinal, scan_mid_s=mid,
               alignment_wait_s=alignment_wait, sampled_sectors=scan.known,
               nearest_m=scan.nearest_m, command=asdict(cmd),
               feedback=self.planner.feedback,
               health=flight_health.diagnostics(self.pilot,c.sent,p,mid,camera.capture_s,
                                               watchdog=self.watch.report),
               environment=horizon_scan.log_fields(scan,l.horizon_m,l.half_height_m))
        return cmd


class Run:
    def __init__(self, config, fence_path, camera_cfg, output_dir, port, sysid, topic, frame,
                 lidar_id, bridge_path, *, trusted=False, surveyed=False, automatic=None):
        if trusted is not True or surveyed is not True:
            raise ValueError("Review the bird, trusted software and surveyed flight area.")
        if not isinstance(config, local_guidance.Limits):
            raise ValueError("Choose measured aircraft limits.")
        self.config, self.fence = config, Path(fence_path)
        self.port, self.system, self.bridge = port, sysid, bridge_path
        self.camera = bird_stream.BirdStream(camera_cfg, output_dir, trusted=True)
        self.scanner = livox_input.ROSFeed(topic, frame, lidar_id)
        self.ready, self.prepared, self.done = (threading.Event() for _ in range(3))
        self.automatic = automatic
        self.can_finish, self.finish_requested = threading.Event(), threading.Event()
        if automatic is not None:
            if __package__:
                from . import field_plan, runway_plan
            else:
                import field_plan, runway_plan
            if type(automatic) not in (runway_plan.Site, field_plan.Site):
                raise ValueError("Automatic operation requires a reviewed launch and recovery site.")
            automatic.check(config)
        self.cancel = threading.Event()
        self.status = "Connecting while disarmed."
        self.thread = None

    def start(self):
        if self.thread is not None or self.cancel.is_set():
            raise ValueError("This session is single-use.")
        self.heartbeat = time.monotonic()
        self.thread = threading.Thread(target=self._worker, name="Integrated survey", daemon=False)
        self.thread.start()

    def finish(self):
        if not self.can_finish.is_set() or self.cancel.is_set() or self.done.is_set():
            raise ValueError("An automatic survey must be active before requesting landing.")
        self.finish_requested.set()
        self.can_finish.clear()

    def prepare(self):
        if self.automatic is not None:
            raise ValueError("Automatic control is already selected.")
        if not self.ready.is_set() or self.prepared.is_set() or self.cancel.is_set() or self.done.is_set():
            raise ValueError("Finish the disarmed review first. Only one preparation is allowed.")
        self.prepared.set()

    def poll(self):
        self.heartbeat = time.monotonic()
        return self.status

    def stop(self):
        self.cancel.set()

    def _guard(self):
        if self.cancel.is_set():
            raise InterruptedError("Session stopped by operator.")
        if time.monotonic()-self.heartbeat > .65:
            raise ValueError("Operator display stopped responding.")
        if self.camera.done.is_set():
            raise ValueError(self.camera.error or "Camera ended.")

    def _connect(self, pilot, channel):
        start = time.monotonic()
        needed = {"HEARTBEAT", "SYS_STATUS", "GLOBAL_POSITION_INT", "EXTENDED_SYS_STATE", "BATTERY_STATUS"}
        if self.automatic is not None:
            needed.update(("MISSION_CURRENT","ATTITUDE","HOME_POSITION"))
        while True:
            self._guard()
            pilot.pump()
            channel.poll()
            if self.camera.error:
                raise ValueError(self.camera.error)
            missing = needed.difference(pilot.link.seen)
            if not channel.mode_id or not channel.fence_ok:
                wait = "Waiting for PX4 mode registration and clear fence status."
            elif self.automatic is not None and channel.vehicle != "GROUND":
                wait = "Waiting for disarmed ground, independent RC, mission and PX4 preflight checks."
            elif missing:
                wait = "Waiting for " + ", ".join(sorted(missing))
            else:
                try:
                    self.camera.snapshot()
                    self.scanner.snapshot()
                    break
                except ValueError as exc:
                    wait = str(exc)
            self.status = wait
            if time.monotonic()-start > 45:
                raise ValueError("Connection timed out. " + wait)
        self.status = "Inspecting the onboard fence, action and airspeed settings while disarmed."
        proof = pilot.inspect()
        self._guard()
        channel.poll()
        self.camera.snapshot()
        self.scanner.snapshot()
        return proof

    def _guide(self, pilot, channel, log):
        slot = channel.mode_id - 22
        self.status = (f"Disarmed checks passed. Verify External Mode {slot} and recovery switch. "
                       "Pilot controls launch. Prepare once airborne in Position or Mission.")
        self.ready.set()
        while not self.prepared.is_set():
            self._guard()
            pilot.pump()
            channel.poll()
            self.camera.snapshot()
            self.scanner.snapshot()
        self.ready.clear()
        self._guard()
        self.status = "Checking the airborne aircraft and fence. Remain in the current mode."
        proof = pilot.prepare()
        _write(log, airborne=proof)
        driver = Driver(pilot, channel, self.scanner, self.camera, self.config, self._guard, log)
        while True:
            self._guard()
            pilot.pump()
            cmd = driver.tick()
            if cmd is None:
                continue
            if channel.active:
                text = f"PX4 ACTIVE   {cmd.state}   {math.degrees(cmd.course)%360:.0f}°   {cmd.eas:.1f} m/s EAS"
                if cmd.distance is not None:
                    text += f"   Bird {cmd.distance:.1f} m   Goal {self.camera.cfg.desired:g} m"
                self.status = text + "   " + cmd.detail
            elif channel.state == "READY":
                self.status = f"Ready. Pilot can select RaptorBench (External Mode {slot}) by RC."
            else:
                self.status = "Checking guidance stream and RC. Keep the current mode."

    def _worker(self):
        log = None
        try:
            with ExitStack() as stack:
                stack.callback(self.camera.close)
                stack.callback(self.scanner.close)
                self.scanner.start()
                self.camera.start()
                port = stack.enter_context(serial.Serial(
                    self.port, 115200, timeout=.005, write_timeout=.18, exclusive=True))
                # The 4.7 bridge protocol calls its extended health
                # handshake "runway". Both automatic profiles need it.
                channel = px4_bridge.Channel.spawn(self.bridge, self.system, runway=self.automatic is not None)
                stack.callback(channel.close)
                if self.automatic is None:
                    pilot = flight_input.PilotLink(port, self.system, self.cancel, self.fence, self.config,
                                                   fence_health=channel.fence_health)
                else:
                    if __package__:
                        from . import runway_link, runway_session
                    else:
                        import runway_link, runway_session
                    pilot = runway_link.AutomaticPilot(port, self.system, self.cancel, self.fence,
                                                    self.config, self.automatic, channel)
                proof = self._connect(pilot, channel)
                log = (self.camera.folder / "guidance.jsonl").open("x", encoding="utf-8")
                cfg = self.camera.cfg
                _write(log, ground=proof, limits=asdict(self.config), fence_sha256=pilot.guard.digest.hex(),
                       bird=cfg.selection.label, class_id=cfg.selection.class_id,
                       model_sha256=cfg.selection.digest, desired_m=cfg.desired, minimum_m=cfg.minimum)
                try:
                    if self.automatic is None:
                        self._guide(pilot, channel, log)
                    else:
                        runway_session.Sortie(self, pilot, channel, log, Driver, _write).execute()
                except Exception as exc:
                    self.status = "Pilot take over. " + str(exc)
                    raise
        except Exception as exc:
            self.status = "Pilot verify independent control. " + (str(exc) or type(exc).__name__)
        finally:
            self.cancel.set()
            self.ready.clear()
            self.can_finish.clear()
            try:
                if log:
                    with log:
                        _write(log, ended=self.status)
            except Exception:
                self.status += " Could not finish the guidance log."
            self.done.set()
