"""One supervised observation session. The serial worker alone owns PX4."""
from collections import deque
from dataclasses import replace
from datetime import datetime
import math
import json
from pathlib import Path
from queue import Queue, Empty, Full
from threading import Event, Thread, Lock
import time

if __package__:
    from . import station
    from .survey_pace import Sample, Pace, validate_profile
    from .survey_link import Link, mode
    from .scene_watch import SceneWatch
else:
    import station
    from survey_pace import Sample, Pace, validate_profile
    from survey_link import Link, mode
    from scene_watch import SceneWatch


class Session:
    def __init__(self, cfg, device, system, map_path, folder, *, warning_m, margin_m=None):
        validate_profile(cfg)
        self.scene = SceneWatch(warning_m)
        self.scene_permission = None
        self.last_scene_state = None
        self.last_scene_version = 0
        if not Path(folder).is_dir() or not Path(map_path).is_file():
            raise ValueError("Select an output folder and a mapped exclusions file.")
        self.device, self.system, self.path = device, system, Path(map_path)
        self.boundary = None
        self.last_boundary_state = None
        if self.path.suffix.lower() == ".plan":
            if __package__:
                from .area_guard import AreaGuard
            else:
                from area_guard import AreaGuard
            self.boundary = AreaGuard(self.path, margin_m)
        elif self.path.suffix.lower() != ".json" or margin_m is not None:
            raise ValueError("Choose a study .plan with a margin or a legacy exclusion .json without one.")
        dest = Path(folder) / datetime.now().strftime("survey_%Y%m%d_%H%M%S_%f")
        self.cfg = replace(cfg, output=dest)
        self.stop = Event()
        self.reset = Event()
        self.block = Event()
        self.log_failed = Event()
        self.camera_down = Event()
        self.events = Queue()
        self.action = Queue(1)
        self.images = Queue(1)
        self.lock = Lock()
        self.samples = deque(maxlen=32)
        self.overflow = False
        self.latest = None
        self.pace = None
        self.event_file = None
        self.panel_seen = None
        self.link = None
        self.camera_thread = Thread(target=self._camera, daemon=True)
        self.worker = Thread(target=self.run, daemon=True)

    def start(self):
        self.worker.start()

    def close(self):
        self.block.set()
        self.stop.set()

    def note(self, message):
        self.events.put(("note", message))
        if self.event_file is not None and not self.log_failed.is_set():
            try:
                self.event_file.write(json.dumps({"host_monotonic_s":time.monotonic(),
                                                  "event":str(message)})+"\n")
                self.event_file.flush()
            except (OSError,ValueError):
                self._log_failure()

    def _log_failure(self):
        with self.lock:
            self.log_failed.set()
            self.block.set()
        self.events.put(("note","Survey event log unavailable. Check storage and take pilot control."))

    def clear_operator_stop(self):
        # A manual reapproval can clear an operator stop, never a storage fault.
        with self.lock:
            if self.log_failed.is_set():
                raise ValueError("Survey log failed. Check storage and start a new session.")
            self.block.clear()

    def panel_alive(self):
        return self.panel_seen is None or 0 <= time.monotonic()-self.panel_seen < 1.5

    def submit(self, op, *args):
        if self.stop.is_set():
            raise ValueError("Session closed.")
        if op in ("halt", "return", "reset"):
            self.block.set()
        try:
            self.action.put_nowait((time.monotonic(), op, args))
        except Full:
            raise ValueError("Another request is pending. Use independent pilot control.") from None

    def capture(self, received, w, h, row):
        sample = Sample(received, w, h, row)
        with self.lock:
            self.latest = sample
            if len(self.samples) == self.samples.maxlen:
                self.overflow = True
            self.samples.append(sample)

    def ready(self):
        with self.lock:
            return (self.panel_alive() and not self.stop.is_set() and not self.camera_down.is_set()
                    and not self.log_failed.is_set()
                    and self.latest is not None and self.latest.timely(time.monotonic()))

    def _require_boundary(self):
        if self.boundary is None:
            raise ValueError("Legacy exclusions allow recording and review only. "
                             "Choose a verified study area .plan for Mission or airspeed.")
        return self.boundary

    def boundary_token(self):
        # Called from the panel. Only read an immutable snapshot, never the serial port.
        boundary = self._require_boundary()
        state = boundary.status
        if not boundary.readback or state.state != "inside":
            raise ValueError("Review the stored area and check position before approval.")
        return state.serial

    def _approve_boundary(self, args, index):
        self._require_boundary().approve(self.link,args[index] if len(args)>index else None)

    def require_view(self):
        self._require_boundary().veto_check(self.link)
        if self.scene_permission is None:
            raise ValueError("No current forward-view approval.")
        self.scene.require(time.monotonic(), self.scene_permission)
        if self.block.is_set() or not self.ready():
            raise ValueError("Permission cancelled or camera not ready.")

    def _before_send(self):
        self.require_view()
        # A new sample could invalidate the track while the serial worker is
        # logging or packing the request. Do not send on the previous frame.
        if self.pace is not None:
            with self.lock:
                if self.samples or self.overflow:
                    raise ValueError("Unreviewed camera data arrived. Check the track again.")

    def _scene_log(self):
        status = self.scene.snapshot(time.monotonic())
        trip = self.scene.trip_since(self.last_scene_version)
        if trip is not None and trip.state != self.last_scene_state:
            self.note(f"Forward view {trip.state}. {trip.message}")
            self.last_scene_state = trip.state
        if status.state != self.last_scene_state:
            if status.state == "observed":
                self.note("Stereo samples available. Unobserved obstacles remain possible.")
            self.last_scene_state = status.state
        self.last_scene_version = status.version

    def _camera(self):
        def show(left, row):
            if self.images.empty():
                with self.lock:
                    received = self.latest.received if self.latest else 0
                self.images.put_nowait((station.preview(left, row), row, received))
        try:
            station.process_stream(self.cfg, self.stop, self.reset, show, receiver=self.link.monitor,
                                   live_sample=self.capture, scene=self.scene)
        except Exception as exc:
            self.note(f"Camera stopped. {exc}")
        finally:
            self.camera_down.set()
            self.block.set()

    def halt(self, reason):
        self.scene_permission = None
        self.pace = None
        self.link.pacing = False
        self.note(f"{reason} No more speed requests. PX4 may retain the last speed. Pilot check required.")

    def _launch_ready(self):
        self.require_view()
        return True

    def _handle(self, op, args):
        link = self.link
        if op == 'read':
            approved = link.inspect(self.path)
            self.note(f"Read mission {approved.signature[:12]} on PX4 #{self.system}.")
            self.events.put(('plan', approved))
        elif op == 'start':
            if not self.ready() or self.block.is_set():
                raise ValueError("Check the live camera and reconnect if launch was cancelled.")
            self._approve_boundary(args,2)
            self.scene_permission = self.scene.require(time.monotonic(), args[1])
            try:
                self.note(f"Pilot requested Mission for {args[0][:12]}.")
                link.start(self.path, args[0], self._launch_ready)
            finally:
                self.scene_permission = None
        elif op == 'return':
            self.halt("Return requested.")
            link.return_home()
        elif op == 'halt':
            self.halt("Stopped by pilot.")
        elif op == 'reset':
            self.halt("New camera search.")
            self.reset.set()
            with self.lock:
                self.samples.clear()
                self.latest = None
            self.clear_operator_stop()
        elif op == 'pace':
            if self.pace is not None:
                raise ValueError("Stop the current speed adjustments before enabling a new band.")
            if not self.ready() or self.reset.is_set() or self.block.is_set():
                raise ValueError("Need a fresh live camera frame.")
            self._approve_boundary(args,5)
            version = self.scene.require(time.monotonic(), args[4])
            candidate = Pace(self.cfg, *args[:3])
            with self.lock:
                identity = self.latest.check(self.cfg, time.monotonic())
                if identity != args[3]:
                    raise ValueError("Identity changed after preview. Check bird again.")
                candidate.identity = identity
                self.samples.clear()
                self.overflow = False
            self.scene.require(time.monotonic(), version)
            self._require_boundary().veto_check(link)
            link.enable(candidate.floor, candidate.ceiling)
            self.scene_permission = version
            self.pace = candidate
            self.note(f"Speed feedback on item {link.leg}, track {identity[1]}, goal {self.cfg.desired:g} m, "
                      f"band {candidate.floor:g}–{candidate.ceiling:g} m/s. Watch speed and separation.")
        else:
            raise ValueError("Unknown panel action.")

    def _tick(self):
        if self.boundary is not None:
            status = self.boundary.refresh(self.link)
            if status.state != self.last_boundary_state:
                self.last_boundary_state = status.state
                self.note("Study area • " + status.message)
        self._scene_log()
        with self.lock:
            frames = list(self.samples)
            self.samples.clear()
            overflow, self.overflow = self.overflow, False
        if self.pace is None:
            return
        try:
            self.require_view()
            if self.block.is_set() or not self.link.pacing or not self.ready() or overflow:
                raise ValueError("Vision or permission interrupted.")
            if self.link.conditions() != self.link.leg:
                raise ValueError("End of approved leg.")
            now = time.monotonic()
            for sample in frames:
                self.pace.observe(sample, now)
            if not self.pace.window:
                return
            with self.lock:
                if self.samples or self.overflow:
                    return  # Evaluate all pending samples at the next tick.
            actual = self.link.fresh("VFR_HUD", 1).airspeed
            value = self.pace.request(now, actual, measured_at=self.link.seen["VFR_HUD"][0])
            if value is not None and not self.block.is_set() and not self.stop.is_set():
                self.note(f"Range {frames[-1].row['range_m'] if frames else self.pace.window[-1].row['range_m']:.2f} m, "
                          f"reported airspeed {actual:.2f} m/s, requesting {value:.2f} m/s.")
                if not self.block.is_set():
                    self._before_send()
                    self.link.airspeed(value)
        except (ValueError, TimeoutError) as exc:
            self.halt(str(exc))

    def _display(self):
        try:
            h = self.link.fresh("HEARTBEAT")
            armed = "ARMED" if h.base_mode & 128 else "Disarmed"
            code = mode(h)
            display = {(4,4):"Mission",(4,5):"Return"}.get(code, f"mode {code[0]}/{code[1]}")
            line = f"PX4 #{self.system}  ·  {armed}  ·  {display}"
            for kind, field, label in [("EXTENDED_SYS_STATE","landed_state","flight"),
                                       ("MISSION_CURRENT","seq","item"), ("VFR_HUD","airspeed","m/s")]:
                try:
                    v = getattr(self.link.fresh(kind, 1 if label == "m/s" else 2.5), field)
                    if label == "flight":
                        line += "  ·  "+{1:"ground",2:"in flight",3:"taking off",4:"landing"}.get(v,"unknown")
                    elif label == "item":
                        line += f"  ·  item {v}"
                    elif math.isfinite(v):
                        line += f"  ·  {v:.1f} m/s air"
                except ValueError:
                    pass
        except ValueError:
            line = 'Waiting for PX4 heartbeat. Use independent control if airborne.'
        self.events.put(("state", (line, self.pace is not None)))

    def run(self):
        try:
            import serial
            if self.device not in station.px4_monitor.ports():
                raise ValueError("Select a connected serial port.")
            with serial.Serial(self.device, 115200, timeout=.025, write_timeout=.25) as port:
                port.reset_input_buffer()
                self.link = Link(port, self.system, self.stop, self.note)
                self.link.monitor = station.px4_monitor.Monitor()
                self.link.inhibit_check = self._before_send
                self.link.area_guard = self.boundary
                self.event_file = self.cfg.output.with_suffix(".jsonl").open("x", encoding="utf-8")
                self.note(f"Forward scene warning set to {self.scene.limit_m:g} m.")
                self.camera_thread.start()
                update = 0
                while not self.stop.is_set():
                    self.link.pump()
                    try:
                        t, op, args = self.action.get_nowait()
                    except Empty:
                        pass
                    else:
                        try:
                            if time.monotonic()-t > .6:
                                raise ValueError("Delayed action discarded. Check controller directly.")
                            self._handle(op, args)
                        except (ValueError, TimeoutError) as exc:
                            self.note(f"{exc} Verify the aircraft independently.")
                        finally:
                            self.events.put(("done", op))
                    self._tick()
                    if time.monotonic() >= update:
                        update = time.monotonic()+.2
                        self._display()
        except Exception as exc:
            if not self.stop.is_set():
                self.note(f"Link stopped. {exc} Pilot control required.")
        finally:
            self.close()
            if self.camera_thread.is_alive():
                self.camera_thread.join(3)
            if self.event_file is not None:
                try:
                    self.event_file.close()
                except (OSError, ValueError):
                    self._log_failure()
            self.events.put(("closed", None))
