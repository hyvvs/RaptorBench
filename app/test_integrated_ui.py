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
    from . import integrated as panel, station, station_preset, runway_plan
    from .model_catalog import Selection,file_digest
    from .test_runway_plan import document as plan, site as example_site
    from .test_local_guidance import limits as example_limits
else:
    import integrated as panel, station, station_preset, runway_plan
    from model_catalog import Selection,file_digest
    from test_runway_plan import document as plan, site as example_site
    from test_local_guidance import limits as example_limits


class Variable:
    def __init__(self,value=""):
        self.value=value
        self.observers=[]

    def trace_add(self,event,callback):
        self.observers.append(callback)

    def set(self,value):
        self.value=value
        for callback in self.observers:
            callback()

    def get(self):
        return self.value


class TestedLimits(unittest.TestCase):
    def test_round_trip_all_fields_including_heights_below_sea_level(self):
        sample=replace(example_limits(),low_amsl=-40.,survey_amsl=-10.,high_amsl=0.)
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
        panel._guidance.return_value=station_preset.local_guidance
        mocks={"picker":stack.enter_context(patch.object(panel,"_picker")).return_value}
        for name in ("Tk","Frame","StringVar","BooleanVar","Checkbutton","Label","ttk.Style","ttk.Checkbutton",
                     "ttk.Frame","ttk.Label","ttk.Combobox","ttk.Notebook","ttk.Entry",
                     "ttk.Button","ttk.Radiobutton","filedialog.askopenfilename",
                     "filedialog.asksaveasfilename","messagebox.showwarning","messagebox.showinfo"):
            mocks[name]=stack.enter_context(patch("tkinter."+name))
        mocks["StringVar"].side_effect=Variable
        mocks["BooleanVar"].side_effect=Variable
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

    def example_station(self,hand=False):
        if hand:
            if __package__:
                from . import test_field_plan as sample
            else:
                import test_field_plan as sample
        setup=self.root/"camera.json"
        calibration=self.root/"calibration.json"
        calibration.write_text("{}")
        model=self.root/"native.pt"
        model.write_bytes(b"fixture")
        original=Selection(model,file_digest(model),"detect",4,"golden eagle")
        selection=replace(original,class_id=8,label="kite")
        camera=station.Settings(0,model,selection=original,calibration=calibration,
                                desired=60.,minimum=12.)
        station.save_profile(setup,camera)
        fence=self.root/"mission.plan"
        fence.write_text(json.dumps(sample.document() if hand else plan()))
        bridge=self.root/"bridge"
        bridge.touch(mode=0o700)
        values=dict(camera=setup,fence=fence,bridge=bridge,output=self.root,
                    port="/dev/synthetic",sysid="1",topic="/livox/lidar",frame="front",
                    lidar_id="7",desired="58,5",minimum="12")
        files={k:file_digest(values[k]) for k in station_preset.FILES}
        files["calibration"]=file_digest(calibration)
        site=sample.site() if hand else example_site()
        path=self.root/"station.json"
        station_preset.save(path,values|dict(trusted=True,password="not persisted",mode="automatic"),
                            files,selection,example_limits(),**{"field" if hand else "runway":site})
        return path,values,files,camera,selection,site

    def test_templates_are_private_untrusted_and_bound_to_reviewed_files(self):
        path,v,files,camera,bird,site=self.example_station()
        payload=json.loads(path.read_text())
        self.assertEqual(set(payload["settings"]),set(station_preset.FIELDS))
        self.assertNotIn("not persisted",path.read_text())
        self.assertNotIn("automatic",path.read_text())
        with self.assertRaises(FileExistsError):
            station_preset.save(path,v,files,bird,example_limits(),site)
        saved=station_preset.load(path)
        self.assertEqual(saved.camera,camera)
        self.assertEqual(saved.bird,bird)
        self.assertEqual(saved.settings["desired"],"58.5")
        self.assertEqual(saved.runway,site)
        self.assertEqual(saved.limits,example_limits())
        other=self.root/"modified.json"
        for change in (dict(trusted=True),dict(runway={}),dict(runway=payload["runway"]|{"return_pct":1}),
                       dict(settings=payload["settings"]|dict(port="tcp://user:pass@remote")),
                       dict(settings=payload["settings"]|dict(surveyed=True)),
                       dict(limits=payload["limits"]|dict(duration_s=True))):
            other.write_text(json.dumps(payload|change))
            with self.assertRaises(ValueError):
                station_preset.load(other)
        for part in (v["fence"],v["bridge"],camera.calibration):
            old=part.read_bytes()
            part.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError,"changed"):
                station_preset.load(path)
            part.write_bytes(old)
        station_preset.save(self.root/"pilot.json",v,files,bird,example_limits())
        self.assertIsNone(station_preset.load(self.root/"pilot.json").runway)

    def test_auto_open_approval_arm_finish_and_stop(self):
        fake=self.desktop()
        path,v,files,camera,bird,site=self.example_station()
        fake["filedialog.askopenfilename"].return_value=str(path)
        fake["picker"].selection.return_value=bird
        job=Mock(done=Event(),can_finish=Event())
        job.poll.return_value="Survey"
        with patch.object(panel,"_run",return_value=job) as create, \
             patch.object(runway_plan,"load",wraps=runway_plan.load) as inspect_plan, \
             patch.object(panel.px4_monitor,"ports") as ports, \
             patch.object(panel.subprocess,"Popen") as spawn:
            panel.main()
            actions={kw["text"]:kw["command"] for _,kw in fake["ttk.Button"].call_args_list}
            poll=fake["Tk"].return_value.after.call_args.args[1]
            auto=next(k for _,k in fake["ttk.Radiobutton"].call_args_list if k["value"]=="automatic")
            approvals=[args.kwargs["variable"] for args in fake["Checkbutton"].call_args_list]
            start=actions["Start  ·  Arm and fly"]
            finish=actions["Finish & land"]
            auto["variable"].set("automatic")
            for var in approvals:
                var.set(True)
            actions["Open station…"]()
            fake["messagebox.showwarning"].assert_not_called()
            fake["picker"].restore.assert_called_once_with(bird.path,bird)
            self.assertEqual(auto["variable"].get(),"pilot")
            self.assertFalse(any(v.get() for v in approvals))
            start()
            create.assert_not_called()
            ports.assert_not_called()
            spawn.assert_not_called()
            auto["variable"].set("automatic")
            auto["command"]()
            for var in approvals[:2]:
                var.set(True)
            start()
            create.assert_not_called()
            for var in approvals[:3]:
                var.set(True)
            actions["Connect while disarmed"]()
            create.assert_not_called()
            start()
            start()
            inspect_plan.assert_called_once()
            args,kwargs=create.call_args
            self.assertEqual(args[2],replace(camera,selection=bird,desired=58.5))
            self.assertEqual(kwargs,dict(automatic=site,trusted=True,surveyed=True))
            create.assert_called_once()
            job.start.assert_called_once()
            actions["Prepare airborne control"]()
            job.prepare.assert_not_called()
            finish()
            job.finish.assert_not_called()
            job.can_finish.set()
            poll()
            finish()
            finish()
            job.finish.assert_called_once()
            actions["Stop session"]()
            job.stop.assert_called_once()
            job.done.set()
            poll()
            self.assertEqual(auto["variable"].get(),"pilot")
            self.assertFalse(any(v.get() for v in approvals))

    def test_hand_template_is_unarmed_and_cannot_mix_workflows(self):
        path,values,files,camera,bird,field=self.example_station(hand=True)
        saved=station_preset.load(path)
        self.assertEqual(saved.field,field)
        self.assertIsNone(saved.runway)
        payload=json.loads(path.read_text())
        self.assertEqual(payload["format"],station_preset.FIELD_FORMAT)
        self.assertNotIn("runway",payload)
        self.assertNotIn("launch_ready",payload)
        other=self.root/"invalid.json"
        with self.assertRaises(ValueError):
            station_preset.save(other,values,files,bird,example_limits(),example_site(),field=field)
        for change in (dict(field=None),dict(format=station_preset.FORMAT),dict(field_clear=True),
                       dict(runway=None),dict(field=asdict(example_site()))):
            other.write_text(json.dumps(payload|change))
            with self.assertRaises(ValueError):
                station_preset.load(other)
        raw={k:str(v) for k,v in asdict(field).items()}
        with patch.object(panel,"_run") as create:
            for clear,ready in ((True,False),(False,True),(False,False)):
                with self.assertRaisesRegex(ValueError,"hand-launch"):
                    panel.create_session(camera,values,self.raw,trusted=True,surveyed=True,
                                         automatic=raw,hand=True,runway_clear=True,
                                         field_clear=clear,launch_ready=ready)
            create.assert_not_called()

    def test_hand_launch_requires_own_approvals_and_finish(self):
        fake=self.desktop()
        path,v,files,camera,bird,field=self.example_station(hand=True)
        fake["filedialog.askopenfilename"].return_value=str(path)
        second=self.root/"reopened.json"
        fake["filedialog.asksaveasfilename"].return_value=str(second)
        fake["picker"].selection.return_value=bird
        job=Mock(done=Event(),can_finish=Event())
        job.poll.return_value="Survey"
        with patch.object(panel,"_run",return_value=job) as create:
            panel.main()
            actions={kw["text"]:kw["command"] for _,kw in fake["ttk.Button"].call_args_list}
            poll=fake["Tk"].return_value.after.call_args.args[1]
            modes={kw["value"]:kw for _,kw in fake["ttk.Radiobutton"].call_args_list}
            approvals=[args.kwargs["variable"] for args in fake["Checkbutton"].call_args_list]
            hand=modes["hand"]
            start=actions["Start  ·  Arm launch detection"]
            actions["Open station…"]()
            self.assertEqual(hand["variable"].get(),"pilot")
            actions["Check local hand-launch plan"]()
            fake["messagebox.showinfo"].assert_called_once()
            actions["Save station as…"]()
            self.assertEqual(station_preset.load(second).field,field)
            start()
            create.assert_not_called()
            for var in approvals:
                var.set(True)
            hand["variable"].set("hand")
            hand["command"]()
            self.assertFalse(any(v.get() for v in approvals))
            for var in approvals[:3]:
                var.set(True)
            start()
            create.assert_not_called()
            approvals[3].set(True)
            actions["Start  ·  Arm and fly"]()
            actions["Connect while disarmed"]()
            create.assert_not_called()
            start()
            start()
            fake["messagebox.showwarning"].assert_not_called()
            create.assert_called_once()
            self.assertEqual(create.call_args.kwargs,dict(trusted=True,surveyed=True,automatic=field))
            job.start.assert_called_once()
            actions["Prepare airborne control"]()
            job.prepare.assert_not_called()
            actions["Finish & land"]()
            job.finish.assert_not_called()
            job.can_finish.set()
            poll()
            actions["Finish & land"]()
            actions["Finish & land"]()
            job.finish.assert_called_once()
            actions["Stop session"]()
            job.stop.assert_called_once()
            job.done.set()
            poll()
            self.assertEqual(hand["variable"].get(),"pilot")
            self.assertFalse(any(v.get() for v in approvals))

    def test_terrain_choice_hand_only_and_strict_boolean(self):
        path,values,files,_,bird,field=self.example_station(hand=True)
        legacy=json.loads(path.read_text())
        self.assertNotIn("terrain_glide",legacy["field"])
        self.assertIs(station_preset.load(path).field.terrain_glide,False)
        for v in (0,1,"false","true",None,[],{}):
            path.write_text(json.dumps(legacy | dict(field=legacy['field'] | dict(terrain_glide=v))))
            with self.subTest(value=v),self.assertRaises(ValueError):
                station_preset.load(path)
        path.write_text(json.dumps(legacy | dict(field=legacy['field'] | dict(terrain_glide=True,extra=True))))
        with self.assertRaises(ValueError):
            station_preset.load(path)
        chosen=replace(field,terrain_glide=True)
        new=self.root/"glide.json"
        station_preset.save(new,values,files,bird,example_limits(),field=chosen)
        self.assertIs(station_preset.load(new).field.terrain_glide,True)
        with self.assertRaises(ValueError):
            panel._site(asdict(example_site())|{"terrain_glide":True},values["fence"],example_limits())

    def test_terrain_glide_selection_requires_new_approval_and_survives_reload(self):
        fake=self.desktop()
        path,_,_,_,bird,field=self.example_station(hand=True)
        new=self.root/"selected.json"
        fake["filedialog.askopenfilename"].side_effect=[str(path),str(new),str(path),str(new)]
        fake["filedialog.asksaveasfilename"].return_value=str(new)
        fake["picker"].selection.return_value=bird
        job=Mock(done=Event(),can_finish=Event())
        with patch.object(panel,"_run",return_value=job) as create:
            panel.main()
            actions={kw["text"]:kw["command"] for _,kw in fake["ttk.Button"].call_args_list}
            hand=next(kw for _,kw in fake["ttk.Radiobutton"].call_args_list if kw["value"]=="hand")
            glide=fake["ttk.Checkbutton"].call_args.kwargs["variable"]
            approvals=[args.kwargs["variable"] for args in fake["Checkbutton"].call_args_list]
            actions["Open station…"]()
            self.assertIs(glide.get(),False)
            hand["variable"].set("hand")
            hand["command"]()
            for var in approvals:
                var.set(True)
            glide.set(True)
            self.assertFalse(any(v.get() for v in approvals))
            actions["Start  ·  Arm launch detection"]()
            create.assert_not_called()
            actions["Check local hand-launch plan"]()
            self.assertIn("FW_LND_USETER = 2",fake["messagebox.showinfo"].call_args.args[1])
            actions["Save station as…"]()
            for expected in [True,False,True]:
                actions["Open station…"]()
                self.assertIs(glide.get(),expected)
                self.assertEqual(hand["variable"].get(),"pilot")
                self.assertFalse(any(v.get() for v in approvals))
            hand["variable"].set("hand")
            hand["command"]()
            for var in approvals:
                var.set(True)
            actions["Start  ·  Arm launch detection"]()
            create.assert_called_once()
            self.assertEqual(create.call_args.kwargs["automatic"],replace(field,terrain_glide=True))
            fake["messagebox.showwarning"].assert_not_called()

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
