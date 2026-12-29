"""Private, one-shot link to the Linux PX4 ROS 2 external mode process."""
from __future__ import annotations

import math
from pathlib import Path
import socket
import subprocess
import sys
import time


class Channel:
    def __init__(self, sock, process=None, *, runway=False):
        self.runway = runway
        self.vehicle = None
        self.socket, self.process = sock, process
        sock.setblocking(False)
        self.mode_id = self.state = self.received = self.sent = self.activated = None
        self.fence_ok = False
        self.seq = 0
        self.failure = None

    @classmethod
    def spawn(cls, path, system, *, runway=False):
        if not sys.platform.startswith("linux") or type(system) is not int or not 1 <= system <= 245:
            raise ValueError("The bridge requires Linux and one valid PX4 system ID.")
        path = Path(path).resolve(strict=True)
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            with child:
                process = subprocess.Popen(
                    [str(path), str(child.fileno()), str(system)] + (["runway"] if runway else []),
                    pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL)
            return cls(parent, process, runway=runway)
        except BaseException:
            parent.close()
            raise

    @property
    def active(self):
        return self.state == "ACTIVE"

    def _accept(self, raw, now):
        message = raw.decode("ascii")
        if message.startswith("STOP "):
            raise ValueError("PX4 bridge stopped. " + message[5:])
        fields = message.split(" ")
        if (len(fields) != (4 if self.runway else 3) or fields[1] not in {str(n) for n in range(23, 31)}
                or fields[2] not in ("0", "1")):
            raise ValueError("Unexpected PX4 bridge response.")
        state, mode, fence = fields[:3]
        if self.runway:
            stages = {"PRIMING": ("WAIT", "GROUND", "MISSION"),
                      "READY": ("MISSION",), "ACTIVE": ("SURVEY",)}
            if fields[3] not in stages.get(state, ()) or (fields[3] != "WAIT" and fence != "1"):
                raise ValueError("Invalid PX4 runway status.")
            self.vehicle = fields[3]
        allowed = {None: ("PRIMING",), "PRIMING": ("PRIMING", "READY"),
                   "READY": ("READY", "ACTIVE"), "ACTIVE": ("ACTIVE",)}
        if (state not in allowed[self.state] or self.mode_id not in (None, int(mode))
                or state != "PRIMING" and not self.seq):
            raise ValueError("Unexpected PX4 external mode transition.")
        if fence != "1" and (state != "PRIMING" or self.seq or self.fence_ok):
            raise ValueError("PX4 fence breached or health message missing.")
        self.state, self.mode_id, self.received = state, int(mode), now
        self.fence_ok = fence == "1"
        if self.active and self.activated is None:
            self.activated = now

    def poll(self):
        if self.failure:
            raise ValueError(self.failure)
        try:
            now = time.monotonic()
            if self.sent is not None and (now-self.sent >= .25 or now-self.received > .35):
                raise ValueError("Guidance or bridge status timeout.")
            # A disarmed fence download can queue several seconds of reports.
            for _ in range(6 if self.seq else 256):
                try:
                    raw, _, flags, _ = self.socket.recvmsg(128)
                except BlockingIOError:
                    break
                if not raw or flags & socket.MSG_TRUNC:
                    raise ValueError("PX4 bridge disconnected or truncated reply.")
                self._accept(raw, now)
            else:
                raise ValueError("PX4 bridge status backlog.")
            if self.received is not None and now-self.received > .35:
                raise ValueError("Stale PX4 bridge status.")
            if self.process is not None and self.process.poll() is not None:
                raise ValueError("PX4 bridge exited.")
        except Exception as exc:
            self.failure = str(exc) or "PX4 bridge failure."
            raise

    def fence_health(self):
        self.poll()
        return self.fence_ok

    def send(self, command):
        self.poll()
        c, a, v = command.course, command.altitude, command.eas
        if not self.fence_ok or not (-math.pi <= c <= math.pi and -1000 <= a <= 20000 and 0 < v <= 200):
            raise ValueError("Bridge unready or invalid aircraft command.")
        stamp = time.monotonic_ns()
        payload = f"RB1 {self.seq+1} {stamp} {c:.10g} {a:.10g} {v:.10g}".encode("ascii")
        if self.socket.send(payload) != len(payload):
            raise IOError("Incomplete guidance packet.")
        self.sent = stamp/1e9
        self.seq += 1

    def close(self):
        self.socket.close()
        if self.process is None:
            return
        try:
            self.process.wait(timeout=1.5)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=1.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
