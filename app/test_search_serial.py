"""Generated search through two local pseudo-terminals, no attached devices.

The scripted peers exercise the protocol and requested item selection only.
They cannot test airborne behaviour, sensing performance or PX4 firmware.
"""
import json
import os
from pathlib import Path
from queue import Empty
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
import unittest

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import search_plan,search_watch
    from .diversion import Envelope
    from .test_area_guard import Mixed
    from .test_search_plan import sample,wire
else:
    import search_plan,search_watch
    from diversion import Envelope
    from test_area_guard import Mixed
    from test_search_plan import sample,wire


class _Peer(Mixed):
    """Reuse the 4.3 mission/fence protocol peer with this study's telemetry."""
    def __init__(self,generated):
        super().__init__()
        self.items=wire(generated.document["mission"]["items"])
        self.fence.items=[c.MAVLink_mission_item_int_message(
            246,190,0,c.MAV_FRAME_GLOBAL_INT,c.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            0,0,240.,0,0,0,420000000,120000000,0.,c.MAV_MISSION_TYPE_FENCE)]
        self.fence.count=1
        self.seq=0
        self.stamp=0

    def emit(self,packet):
        # Synthetic level ground track 115 m before survey item 3.
        if packet.get_type()=="GLOBAL_POSITION_INT":
            lat,lon=(420011551,120017188) if self.armed else (420000000,120000000)
            packet=c.MAVLink_global_position_int_message(
                self.stamp,lat,lon,170000,70000,-1087,1034,0,13641)
        if packet.get_type()=="ATTITUDE":
            # Bank after the scripted item confirmation, before rejoining.
            packet=c.MAVLink_attitude_message(self.stamp,.15 if self.seq==6 else 0.,0.,2.380905,0.,0.,0.)
        super().emit(packet)

    def publish(self,airborne):
        self.stamp=max(self.stamp+1,int(time.monotonic()*1000) % (1 << 32))
        self.armed=airborne
        if airborne:
            self.main,self.sub=4,4
            if not self.seq:
                self.seq=3
        self.telemetry(airborne=airborne,seq=self.seq,stamp=self.stamp)


@unittest.skipUnless(hasattr(os,"openpty"),"POSIX pseudo-terminals needed")
class SearchSerialTests(unittest.TestCase):
    def test_scanner_rejoin_and_stop(self):
        import select

        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root=Path(tmp.name)
        template=root/"area.plan"
        doc=sample()
        doc["mission"]["plannedHomePosition"]=[42.,12.,100.]
        doc["geoFence"]["circles"][0]["circle"]={"center":[42.,12.],"radius":240.}
        template.write_text(json.dumps(doc),encoding="utf-8")
        generated=search_plan.make(template,bearing_deg=0,launch_m=75,altitude_m=70,
                                    spacing_m=90,margin_m=8,radius_m=18,cruise_mps=15,budget_m=80000)
        output=generated.save(root/"generated.plan")

        def pair():
            master,slave=os.openpty()
            self.addCleanup(os.close,master)
            self.addCleanup(os.close,slave)
            return master,os.ttyname(slave)
        px,device=pair()
        sensor,scanner=pair()
        session=search_watch.Session(device,13,scanner,generated,output,
                                     Envelope(18,8,20,.4,130,4),root)
        peer=_Peer(generated)
        done,flying,obstacle=Event(),Event(),Event()
        changes,errors,events=[],[],[]
        scanner_packets=[]

        def peers():
            parser=c.MAVLink(None)
            encoder=c.MAVLink(None,srcSystem=14,srcComponent=191)
            # Exercise wraparound while delivering valid adjacent sequences.
            encoder.seq=254
            next_sample=next_telem=0.
            try:
                while not done.is_set():
                    if select.select([px],[],[],.01)[0]:
                        for message in parser.parse_buffer(os.read(px,4096)) or []:
                            if message.get_type()=="MISSION_SET_CURRENT":
                                changes.append((message.target_system,message.target_component,message.seq))
                                peer.seq=message.seq
                                next_telem=0.
                            else:
                                peer.write(message.get_msgbuf())
                    now=time.monotonic()
                    if now>=next_telem:
                        peer.publish(flying.is_set())
                        next_telem=now+.06
                    if peer.inbox:
                        os.write(px,bytes(peer.inbox))
                        peer.inbox.clear()
                    if now>=next_sample:
                        # Give the reader an entire quiet interval after the
                        # trigger, so changing data cannot veto it mid-check.
                        first=8500 if obstacle.is_set() and not changes else 45000
                        if first==8500:
                            next_telem=now+.09
                        stamp=int(now*1_000_000)
                        msg=c.MAVLink_obstacle_distance_message(
                            stamp,c.MAV_DISTANCE_SENSOR_LASER,[first]+[45000]*71,
                            5,10,45000,5.,0.,c.MAV_FRAME_BODY_FRD)
                        os.write(sensor,msg.pack(encoder))
                        scanner_packets.append((encoder.seq,stamp,first))
                        encoder.seq=(encoder.seq+1)%256
                        next_sample=now+.1
            except Exception as exc:
                errors.append(exc)

        def until(predicate):
            deadline=time.monotonic()+4
            while time.monotonic()<deadline:
                session.panel_seen=time.monotonic()
                self.assertFalse(errors,errors)
                while True:
                    try:
                        event=session.events.get_nowait()
                    except Empty:
                        break
                    events.append(event)
                    if event[0]=="fatal" or (event[0]=="note" and
                            event[1].startswith(("No authorization","PILOT TAKE OVER"))):
                        self.fail(str(event))
                if predicate():
                    return
                time.sleep(.007)
            self.fail(f"Timeout. Last events {events[-5:]}, item changes {changes}, errors {errors}.")

        def ready():
            if session.watch is None or "ATTITUDE" not in session.watch.link.seen:
                return False
            try:
                return session.feed.snapshot().generation==0
            except ValueError:
                return False

        session.worker.start()
        thread=Thread(target=peers,daemon=True)
        try:
            until(lambda:session.watch is not None)
            thread.start()
            until(ready)
            session.submit("inspect")
            until(lambda:("done","inspect") in events)
            self.assertIsNotNone(session.watch.screen)
            self.assertFalse(changes)
            flying.set()
            until(lambda:session.watch.link.fresh("MISSION_CURRENT").seq==3)
            session.submit("approve")
            until(lambda:("done","approve") in events)
            self.assertIsNotNone(session.watch.authorization)
            self.assertFalse(changes)
            obstacle.set()
            until(lambda:session.watch.rejoin==6)
            self.assertIsNone(session.watch.pending)
            self.assertEqual(changes,[(13,1,6)])
            self.assertIsNotNone(session.watch.authorization)
            session.stop()
            until(lambda:session.watch.authorization is None)
            count=len(scanner_packets)
            until(lambda:len(scanner_packets)>count+1)
            self.assertEqual(changes,[(13,1,6)])
            self.assertFalse(peer.commands)
            self.assertIn(0,[seq for seq,_,_ in scanner_packets])
            self.assertTrue(any(first==8500 for _,_,first in scanner_packets))
        finally:
            done.set()
            session.close()
            if thread.ident is not None:
                thread.join(2)
            session.worker.join(2)
        self.assertFalse(session.worker.is_alive())
        self.assertFalse(thread.is_alive())
        self.assertFalse(errors)
        records=[json.loads(line)["message"] for line in session.output.read_text(encoding="utf-8").splitlines()]
        self.assertTrue(any("PX4 reports item 6" in s for s in records),records)
        self.assertTrue(any("Pilot stop" in s for s in records),records)
