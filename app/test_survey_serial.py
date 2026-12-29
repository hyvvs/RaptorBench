"""Full worker and pyserial on a virtual port with a scripted MAVLink peer."""
from pathlib import Path
from queue import Empty
from tempfile import TemporaryDirectory
from threading import Event, Thread
import os
import json
import time
import unittest
from unittest.mock import patch

from pymavlink.dialects.v20 import common as c
if __package__:
    from . import station, survey_session
    from .scene_warning import SceneWarning
    from .test_scene_warning import RIG, planes
    from .test_area_guard import Mixed, plan as study_plan
    from .model_catalog import Selection, file_digest
else:
    import station, survey_session
    from scene_warning import SceneWarning
    from test_scene_warning import RIG, planes
    from test_area_guard import Mixed, plan as study_plan
    from model_catalog import Selection, file_digest


@unittest.skipUnless(hasattr(os,'openpty'),'POSIX pseudo-terminal needed')
class SerialTests(unittest.TestCase):
    def test_pilot_controlled_session(self):
        import select
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root=Path(tmp.name).resolve()
        detector=root/"fixture.pt"
        detector.write_bytes(b"fixture")
        choice=Selection(detector,file_digest(detector),"detect",14,"golden_eagle")
        cfg=station.Settings(0,detector,selection=choice,calibration=root/"cal.json",minimum=10.,desired=30.)
        path=root/"study.plan"
        path.write_text(json.dumps(study_plan()))
        master,slave=os.openpty()
        self.addCleanup(os.close,master)
        self.addCleanup(os.close,slave)
        device=os.ttyname(slave)
        job=survey_session.Session(cfg,device,13,path,root,warning_m=5.,margin_m=2.)
        peer=Mixed()
        live,airborne,done=Event(),Event(),Event()
        monitor=SceneWarning(RIG,5.)
        view=monitor.check(*planes(8))
        a,b=planes(8)
        b[32:68,150:194] = a[32:68,175:219]
        obstructed=monitor.check(a,b)
        self.assertEqual((view.state,obstructed.state),("observed","near"))
        obstacle=Event()
        feedback=[]
        problems=[]
        def camera(settings,stop,reset,show,receiver,live_sample,scene):
            n=0
            live.set()
            while not stop.wait(.07):
                row=dict(frame=n,segment=1,track_id=5,count=1,state="tracking",range_m=26.,
                         near_m=25.,far_m=27.,detector_sha256=choice.digest,detector_class_id=14,
                         detection_score=.95,stereo_matches=8,stereo_score=.99,x1=50,x2=140,y1=25,y2=80)
                now=time.monotonic()
                reading=obstructed if obstacle.is_set() else view
                scene.update(now,reading,now)
                feedback.append(receiver.snapshot(now))
                live_sample(now,192,96,row)
                n+=1
        def peer_loop():
            decoder=c.MAVLink(None)
            try:
                while not done.is_set():
                    if select.select([master],[],[],.04)[0]:
                        for message in decoder.parse_buffer(os.read(master,4096)) or []:
                            peer.write(message.get_msgbuf())
                    flying=airborne.is_set()
                    peer.telemetry(airborne=flying,seq=2 if flying else 0,
                                   stamp=int(time.monotonic()*1000) % (1 << 32))
                    os.write(master,bytes(peer.inbox))
                    peer.inbox.clear()
            except Exception as exc:
                problems.append(exc)
        def until(predicate):
            end=time.monotonic()+4
            while time.monotonic()<end:
                if predicate():
                    return
                time.sleep(.015)
            self.fail(f"Timeout. Peer errors {problems}. Events {list(job.events.queue)[-5:]}")
        def event(kind):
            end=time.monotonic()+4
            while time.monotonic()<end:
                try:
                    key,data=job.events.get(timeout=.1)
                except Empty:
                    continue
                if key==kind:
                    return data
                if key=="note" and "Verify the aircraft independently" in data:
                    self.fail(data)
            self.fail("Missing event "+kind)
        with patch.object(station,'process_stream',side_effect=camera), \
                patch.object(station.px4_monitor,'ports',return_value=[device]):
            job.start()
            self.assertTrue(live.wait(2))
            thread=Thread(target=peer_loop,daemon=True)
            thread.start()
            try:
                until(lambda: feedback and feedback[-1]["px4_hud_air_mps"]==15.)
                job.submit("read")
                plan=event("plan")
                self.assertEqual(event("done"),"read")
                self.assertEqual(peer.commands,[])
                peer.armed=True
                until(lambda: feedback[-1]["px4_armed"]==1)
                until(lambda:job.scene.snapshot(time.monotonic()).usable)
                job.submit("start",plan.signature,job.scene.require(time.monotonic()),job.boundary_token())
                self.assertEqual(event("done"),"start")
                self.assertTrue(job.link.launched)
                airborne.set()
                until(lambda:job.link.fresh("MISSION_CURRENT").seq==2)
                job.submit("pace",11.,15.,.3,(1,5),job.scene.require(time.monotonic()),job.boundary_token())
                self.assertEqual(event("done"),"pace")
                until(lambda:len(peer.commands)==2)
                obstacle.set()
                until(lambda: job.pace is None)
                self.assertFalse(job.link.pacing)
                self.assertEqual(job.scene.snapshot(time.monotonic()).state,"near")
                self.assertEqual(len(peer.commands),2)
                job.submit("halt")
                self.assertEqual(event("done"),"halt")
                self.assertIsNone(job.pace)
                job.submit("return")
                self.assertEqual(event("done"),"return")
                self.assertEqual([m.command for m in peer.commands],[262,178,262])
                self.assertAlmostEqual(peer.commands[1].param2,14.7,places=4)
                self.assertEqual(peer.commands[-1].param1,5)
            finally:
                done.set()
                thread.join(2)
                job.close()
                job.worker.join(2)
            self.assertFalse(job.worker.is_alive())
            self.assertFalse(problems)
