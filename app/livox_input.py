"""Receive-only ROS 2 interface for Livox ROS Driver 2 CustomMsg.

Use a dedicated local driver with xfer_format=1 and no coordinate transform.
X points forward, Y left, Z up, in metres when the sensor is mounted level
with its axes aligned. The supplied frame name and handle byte cannot prove
mounting, device model, beam coverage or physical identity. No TF or motion
compensation is applied. Missing returns and invalid tags are never converted
to free space. This module has no PX4 interface.

The header and timebase represent the first point in device nanoseconds.
Offset times are relative nanoseconds. Host monotonic time only measures
receipt and elapsed intervals. DDS publication age does not establish true
optical acquisition age or rule out a publisher replaying recorded data.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import re
import threading
import time
from uuid import uuid4

import numpy as np


MAX_AGE = .35
MAX_POINTS = 50_000
MESSAGE_TYPE = "livox_ros_driver2/msg/CustomMsg"


@dataclass(frozen=True)
class Cloud:
    points: np.ndarray
    tags: np.ndarray
    received: float
    stamp_ns: int
    span_s: float
    ordinal: int
    generation: int
    delivery_s: float = 0.
    sequence: int | None = None


def _integer(value, high, label):
    if type(value) is not int or not 0 <= value <= high:
        raise ValueError(f"Invalid Livox {label}.")
    return value


def _decode(msg, frame_id, lidar_id, received, ordinal, generation, delivery_s=0., sequence=None):
    if msg.header.frame_id != frame_id or _integer(msg.lidar_id,255,"device ID") != lidar_id:
        raise ValueError("Unexpected Livox frame or device ID. Check the source and reconnect.")
    n = _integer(msg.point_num,MAX_POINTS,"number of points")
    if n < 2 or len(msg.points) != n:
        raise ValueError("Incomplete Livox cloud or inconsistent point count.")
    stamp = _integer(msg.timebase,2**64-1,"timebase")
    header = msg.header.stamp
    seconds = _integer(header.sec,2**31-1,"header seconds")
    nanos = _integer(header.nanosec,999_999_999,"header nanoseconds")
    if not stamp or stamp != seconds*1_000_000_000+nanos:
        raise ValueError("Livox timestamp and ROS header disagree or are missing.")
    xyz = np.empty((n,3),dtype=np.float64)
    tags = np.empty(n,dtype=np.uint8)
    previous = 0
    for i,point in enumerate(msg.points):
        offset = _integer(point.offset_time,350_000_000,"point time offset")
        if (not i and offset != 0) or offset < previous:
            raise ValueError("Livox offsets must start at zero and follow acquisition order.")
        previous = offset
        coords = point.x,point.y,point.z
        if not all(type(v) in (float,int) and math.isfinite(v) for v in coords):
            raise ValueError("Invalid Livox coordinates.")
        xyz[i] = coords
        tags[i] = _integer(point.tag,255,"tag")
    if previous == 0:
        raise ValueError("Missing intra-cloud Livox timing.")
    xyz.setflags(write=False)
    tags.setflags(write=False)
    return Cloud(xyz,tags,received,stamp,previous/1e9,ordinal,generation,delivery_s,sequence)


class _Stream:
    """A bad frame or time reversal latches until the operator reconnects."""
    def __init__(self,frame_id,lidar_id):
        self.frame_id,self.lidar_id = frame_id,lidar_id
        self.latest = self.first = self.gid = None
        self.ordinal = self.generation = self.last_end_ns = 0
        self.fatal = ""
        self.problem = "Waiting for a Livox publisher and two fresh clouds."

    def _gap(self):
        self.latest = self.first = None
        self.generation += 1
        self.problem = "Livox data stale or interrupted. Waiting for two fresh clouds."

    def fail(self, why):
        if not self.fatal:
            self._gap()
            self.fatal = str(why) or "Livox stream stopped. Reconnect."

    def put(self,msg,received,gid,delivery_s=0.,sequence=None):
        if self.fatal:
            return
        try:
            if not gid or not any(gid) or self.gid not in (None,gid):
                raise ValueError("Livox publisher changed or has no device endpoint. Reconnect.")
            self.gid = gid
            if type(received) not in (float,int) or not math.isfinite(received) or received < 0:
                raise ValueError("Invalid host clock.")
            if not 0 <= delivery_s <= MAX_AGE:
                raise ValueError("Livox transport delay outside limits.")
            stamp = _integer(msg.timebase,2**64-1,"timebase")
            if stamp <= self.last_end_ns:
                raise ValueError("Livox device clock reversed or overlapped. Reconnect.")
            if self.latest:
                dt = (stamp-self.latest.stamp_ns)/1e9
                delta = received-self.latest.received
                if dt <= self.latest.span_s or delta <= 0:
                    raise ValueError("Livox acquisition clock stopped, reversed or overlapped. Reconnect.")
                if (max(dt,delta)>MAX_AGE or
                        (self.latest.sequence is not None and sequence!=self.latest.sequence+1)):
                    self._gap()
            if self.first is not None:
                elapsed = (stamp-self.first.stamp_ns)/1e9
                if abs(received-self.first.received-elapsed)>MAX_AGE:
                    raise ValueError("Livox stream clock drift or queue delay. Reconnect.")
            cloud = _decode(msg,self.frame_id,self.lidar_id,received,self.ordinal+1,self.generation,delivery_s,sequence)
            self.ordinal = cloud.ordinal
            self.last_end_ns = stamp+round(cloud.span_s*1e9)
            if self.latest is not None:
                self.problem = ""
            self.latest = cloud
            if self.first is None:
                self.first = cloud
        except (ValueError,TypeError,AttributeError,OverflowError,IndexError) as exc:
            self.fail(f"Livox stream rejected. {exc}")

    def snapshot(self,now):
        if self.fatal:
            raise ValueError(self.fatal)
        if self.latest:
            age = now-self.latest.received
            if not 0 <= age <= MAX_AGE-self.latest.span_s-self.latest.delivery_s:
                self._gap()
        if self.problem:
            raise ValueError(self.problem)
        return self.latest


def _publisher(node, topic):
    if (node.get_parameter("use_sim_time").value is not False or
            node.count_publishers("/clock") != 0):
        raise ValueError("A simulated ROS clock was detected. Use a separate live ROS domain.")
    sources = node.get_publishers_info_by_topic(topic)
    if not sources:
        return None
    if len(sources) != 1 or sources[0].topic_type != MESSAGE_TYPE:
        raise ValueError("Require one Livox ROS Driver 2 CustomMsg publisher on this topic.")
    gid = bytes(sources[0].endpoint_gid)
    if not any(gid):
        raise ValueError("Missing Livox publisher identity.")
    return gid


def _field(info,key):
    return info.get(key) if isinstance(info,dict) else getattr(info,key,None)


def _delivery(info,gid,now_ns):
    source = _field(info,"source_timestamp")
    if (type(source) is not int or not 0 < source <= now_ns
            or now_ns-source>int(MAX_AGE*1e9)):
        raise ValueError("Livox DDS publication is stale, missing or on a different clock.")
    reported = _field(info,"publisher_gid")
    if reported is not None and bytes(reported).rstrip(b"\0") != gid.rstrip(b"\0"):
        raise ValueError("Livox sample came from a different ROS publisher.")
    return (now_ns-source)/1e9


def _imports():
    try:
        from rclpy import create_node
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from livox_ros_driver2.msg import CustomMsg
    except (ImportError,OSError) as exc:
        raise ValueError("Livox input needs ROS 2 with rclpy and livox_ros_driver2.msg.CustomMsg "
                         "in this Python environment. Source both workspaces before opening the app.") from exc
    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    return Context,create_node,SingleThreadedExecutor,CustomMsg,qos


class ROSFeed:
    """One subscriber and a private executor. No parameters or device settings written."""
    def __init__(self,topic,frame_id,lidar_id):
        if (type(topic) is not str or len(topic)>200 or
                not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+",topic)):
            raise ValueError("Use a full ROS 2 topic such as /livox/lidar.")
        if (type(frame_id) is not str or len(frame_id)>200 or
                not re.fullmatch(r"[A-Za-z0-9_./-]+",frame_id)):
            raise ValueError("Set the exact Livox frame name from the ROS header.")
        self.topic,self.frame_id,self.lidar_id = topic,frame_id,_integer(lidar_id,255,"device ID")
        self._stream = _Stream(frame_id,lidar_id)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = None

    def start(self):
        with self._lock:
            if self._thread or self._stop.is_set():
                raise ValueError("Open a new Livox connection.")
            self._thread = threading.Thread(target=self._run,args=_imports(),daemon=True,
                                            name="Livox ROS 2 input")
            self._thread.start()

    def _run(self,Context,create_node,Executor,CustomMsg,qos):
        ctx = node = executor = None
        try:
            ctx = Context()
            ctx.init(args=[])
            node = create_node("raptor_bench_livox_"+uuid4().hex[:8],context=ctx,
                               use_global_arguments=False,enable_rosout=False,start_parameter_services=False)
            executor = Executor(context=ctx)
            def receive(msg,info):
                received = time.monotonic()
                gid = _publisher(node,self.topic)
                if not gid:
                    raise ValueError("Missing Livox publisher. Reconnect.")
                delay = _delivery(info,gid,time.time_ns())
                sequence = _field(info,"publication_sequence_number")
                if type(sequence) is not int or sequence <= 0:
                    sequence = None  # RMW may return an unsupported value
                with self._lock:
                    self._stream.put(msg,received,gid,delay,sequence)
            node.create_subscription(CustomMsg,self.topic,receive,qos)
            executor.add_node(node)
            while not self._stop.is_set() and ctx.ok():
                executor.spin_once(timeout_sec=.05)
                gid = _publisher(node,self.topic)
                with self._lock:
                    if self._stream.fatal:
                        break
                    if self._stream.gid is not None and gid != self._stream.gid:
                        raise ValueError("Livox publisher left or changed. Reconnect.")
            if not self._stop.is_set():
                raise ValueError("Livox ROS context stopped. Reconnect.")
        except Exception as exc:
            with self._lock:
                self._stream.fail(f"Livox input unavailable. {exc}")
        finally:
            if executor is not None:
                executor.shutdown(timeout_sec=.5)
            if node is not None:
                node.destroy_node()
            if ctx is not None and ctx.ok():
                ctx.shutdown()

    def snapshot(self):
        with self._lock:
            if not self._thread or self._stop.is_set():
                raise ValueError("Livox input is disconnected.")
            return self._stream.snapshot(time.monotonic())

    def close(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.)
