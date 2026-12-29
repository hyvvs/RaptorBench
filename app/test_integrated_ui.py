"""Desktop form and explicit pilot action tests without a display or devices."""
from contextlib import ExitStack
from dataclasses import asdict, replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import integrated as panel, station
    from .model_catalog import Selection,file_digest
else:
    import integrated as panel, station
    from model_catalog import Selection,file_digest


class TestedLimits(unittest.TestCase):
    def test_round_trip_all_fields_including_heights_below_sea_level(self):
        if __package__:
            from .test_local_guidance import limits
        else:
            from test_local_guidance import limits
        sample=replace(limits(),low_amsl=-40.,survey_amsl=-10.,high_amsl=0.)
        raw={k:str(v) for k,v in asdict(sample).items()}
        with TemporaryDirectory() as work:
            path=Path(work)/"limits.json"
            panel.save_limits(path,raw)
            self.assertEqual(panel.read_limits(panel.load_limits(path)),sample)
        with self.assertRaises(ValueError):
            panel.read_limits(raw|{"min_battery_pct":"100"})


class Desktop(unittest.TestCase):
    def setUp(self):
        work=TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root=Path(work.name).resolve()
        limits=SimpleNamespace(FIELDS=(("radius","Radius (m)"),("low_amsl","Floor (m)")),
                               Limits=SimpleNamespace)
        mock=patch.object(panel,"_guidance",return_value=limits)
        mock.start()
        self.addCleanup(mock.stop)
        self.raw=dict(radius="18,5",low_amsl="-6")

    def test_numeric_only_no_overwrite(self):
        path=self.root/"settings.json"
        panel.save_limits(path,self.raw)
        saved=json.loads(path.read_text())
        self.assertEqual(saved,dict(radius=18.5,low_amsl=-6.))
        with self.assertRaises(FileExistsError):
            panel.save_limits(path,self.raw)
        self.assertEqual(panel.read_limits(panel.load_limits(path)),panel.read_limits(self.raw))
        for value in [dict(radius=0,low_amsl=1),saved|dict(port="abc"),
                      saved|dict(radius=True),dict(radius=12),saved|dict(radius=float('nan'))]:
            path.write_text(json.dumps(value))
            with self.assertRaises(ValueError):
                panel.load_limits(path)
        path.write_text('{"radius":12,"radius":20,"low_amsl":0}')
        with self.assertRaises(ValueError):
            panel.load_limits(path)

    def test_profile_binding_and_distances(self):
        weights=self.root/"selected.pt"
        weights.write_bytes(b"fixture")
        sel=Selection(weights,file_digest(weights),"detect",42,"red_kite")
        camera=station.Settings(0,weights,calibration=self.root/"pair.json",selection=sel,
                                 desired=20.,minimum=11.)
        profile=self.root/"camera.json"
        station.save_profile(profile,camera)
        fence=self.root/"area.plan"
        fence.touch()
        bridge=self.root/"bridge"
        bridge.touch(mode=0o700)
        values=dict(camera=profile,fence=fence,output=self.root,bridge=bridge,desired="19,5",
                    minimum="10",port="/dev/synthetic",sysid="2",topic="/livox/lidar",
                    frame="front",lidar_id="7")
        with patch.object(panel,"_run") as constructor:
            for a,b in ((False,False),(True,False),(False,True)):
                with self.assertRaises(ValueError):
                    panel.create_session(camera,values,self.raw,trusted=a,surveyed=b)
            for change in (dict(sysid="0"),dict(lidar_id="256"),dict(desired="nan"),
                           dict(minimum="21"),dict(frame=""),dict(port=""),dict(bridge="")):
                with self.assertRaises(ValueError):
                    panel.create_session(camera,values|change,self.raw,trusted=True,surveyed=True)
            constructor.assert_not_called()
            session=panel.create_session(camera,values,self.raw,trusted=True,surveyed=True)
            session.start.assert_not_called()
            args,kwargs=constructor.call_args
            self.assertEqual(args[2],replace(camera,desired=19.5,minimum=10.))
            self.assertEqual(args[3:],(self.root,"/dev/synthetic",2,"/livox/lidar","front",7,bridge))
            self.assertEqual(kwargs,dict(trusted=True,surveyed=True))
            self.assertEqual(station.read_profile(profile),camera)
            profile.unlink()
            station.save_profile(profile,replace(camera,source=3))
            with self.assertRaisesRegex(ValueError,"changed"):
                panel.create_session(camera,values,self.raw,trusted=True,surveyed=True)
            self.assertEqual(constructor.call_count,1)

    def desktop(self):
        stack=ExitStack()
        self.addCleanup(stack.close)
        mocks={}
        for name in ("Tk","Frame","StringVar","BooleanVar","Checkbutton","Label","ttk.Style",
                     "ttk.Frame","ttk.Label","ttk.Combobox","ttk.Notebook","ttk.Entry",
                     "ttk.Button","messagebox.showwarning"):
            mocks[name]=stack.enter_context(patch("tkinter."+name))
        return mocks

    def test_open_never_connects(self):
        fake=self.desktop()
        with patch.object(panel,"_run") as run,patch.object(panel,"create_session") as create, \
             patch.object(panel.px4_monitor,"ports") as ports,patch.object(panel.subprocess,"Popen") as spawn, \
             patch.object(panel.bird_stream,"load") as load:
            panel.main()
            fake["Tk"].return_value.mainloop.assert_called_once()
            for f in (run,create,ports,spawn,load):
                f.assert_not_called()

    def test_prepare_requires_readiness_only_once_stop_blocks_reentry(self):
        fake=self.desktop()
        session=Mock(ready=Event(),prepared=Event(),done=Event())
        session.poll.return_value="Checking"
        with patch.object(panel,"create_session",return_value=session) as create:
            panel.main()
            actions={kw["text"]:kw["command"] for _,kw in fake["ttk.Button"].call_args_list}
            poll=fake["Tk"].return_value.after.call_args.args[1]
            prepare=actions["Prepare airborne control"]
            prepare()
            actions["Connect while disarmed"]()
            actions["Connect while disarmed"]()
            create.assert_called_once()
            session.start.assert_called_once()
            prepare()
            session.prepare.assert_not_called()
            session.ready.set()
            session.prepared.set()
            poll()
            prepare()
            session.prepare.assert_not_called()
            session.prepared.clear()
            poll()
            prepare()
            prepare()
            session.prepare.assert_called_once()
            actions["Stop session"]()
            actions["Stop session"]()
            session.stop.assert_called_once()
            session.done.set()
            poll()
            prepare()
            session.prepare.assert_called_once()

if __name__=="__main__":
    unittest.main()
