"""Offline geometry and user interface tests with invented coordinates."""
from contextlib import ExitStack, redirect_stdout
from dataclasses import replace
from io import StringIO
import errno
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import site_builder as builder, field_plan, integrated, test_integrated_ui as desktop
    from .test_field_plan import document, params, site, wire, coordinate, limits
    from .survey_map import _plane
else:
    import site_builder as builder, field_plan, integrated, test_integrated_ui as desktop
    from test_field_plan import document, params, site, wire, coordinate, limits
    from survey_map import _plane


def measurements():
    q = builder.Survey(41.,2.,50.,660.,60.,*coordinate(-250.,200.,0.)[:2],90.,75.,480.,55.)
    return builder.Measurements(q,limits(),site())


class Builder(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.source = self.root/"fence.plan"
        self.output = self.root/"mission.plan"
        self.before = json.dumps(document()).encode()
        self.source.write_bytes(self.before)
        self.m = measurements()

    def build(self, **kw):
        return builder.build(self.source,replace(self.m,survey=replace(self.m.survey,**kw)))

    def test_round_trip_mission_and_encoded_px4_readback(self):
        proposal = self.build()
        self.assertEqual(self.output,proposal.save(self.output))
        data = json.loads(self.output.read_text())
        self.assertEqual(data["geoFence"],document()["geoFence"])
        self.assertEqual(data["mission"]["plannedHomePosition"],[41.,2.,50.])
        items = data["mission"]["items"]
        self.assertEqual([v["doJumpId"] for v in items],[1,2,3,4,5])
        self.assertEqual([v["command"] for v in items],[22,17,189,31,21])
        self.assertEqual([v["frame"] for v in items],[3,3,2,3,3])
        self.assertEqual([v["params"][6] for v in items],[50.,50.,0.,25.,5.])
        final = field_plan.review(self.output,wire(data),proposal.area,limits(),site(),params())
        self.assertAlmostEqual(final.approach_deg,90.,delta=.002)
        self.assertAlmostEqual(final.approach_m,480.,delta=.01)
        self.assertAlmostEqual(final.land[2],55.)
        self.assertAlmostEqual(final.return_amsl,105.)
        self.assertEqual(self.before,self.source.read_bytes())

    def test_signed_radii_and_opposite_landing_turns(self):
        for r in (-55.,55.):
            p = self.build(approach_radius_m=r,hold_radius_m=-60.)
            east,north = _plane(p.plan.land[:2])(p.plan.approach[:2],"Approach")
            self.assertAlmostEqual(north,-r,delta=.01)
            self.assertAlmostEqual(east,-480.,delta=.01)
            self.assertEqual(p.document["mission"]["items"][1]["params"][2],-60.)
            self.assertAlmostEqual(p.plan.approach_deg,90.,delta=.002)

    def test_other_bearings_and_negative_touchdown_height(self):
        for bearing in (0.,45.,225.,359.):
            q = replace(self.m.survey,land_lat=41.,land_lon=2.0045,approach_deg=bearing,
                        launch_amsl=58.,approach_m=295.)
            p = builder.build(self.source, replace(self.m,survey=q))
            self.assertEqual(p.plan.land[2],55.)
            self.assertEqual(p.document["mission"]["items"][4]["params"][6],-3.)
            self.assertAlmostEqual(math.remainder(p.plan.approach_deg-bearing,360.),0.,delta=.003)

    def test_invalid_launch_or_recovery_geometry(self):
        for bad in (dict(approach_deg=360.),dict(hold_m=20.),dict(hold_m=990.),
                    dict(land_lon=2.,land_lat=41.),dict(approach_radius_m=0.),
                    dict(hold_radius_m=1.),dict(approach_amsl=50.),dict(approach_m=60.),
                    dict(approach_deg=True),dict(launch_amsl=math.nan),
                    dict(launch_lat=88.),dict(land_lat=42.)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.build(**bad)
        self.assertFalse(self.output.exists())

    def test_polygon_and_exclusion_or_rally_conflict(self):
        doc = document()
        doc["geoFence"] = dict(version=2,circles=[],polygons=[dict(version=1,inclusion=True,
            polygon=[[40.99,1.99],[40.99,2.01],[41.01,2.01],[41.01,1.99]])])
        self.source.write_text(json.dumps(doc))
        draft = self.build()
        canvas = Mock()
        canvas.winfo_width.return_value = 720
        canvas.winfo_height.return_value = 320
        builder.draw(canvas,draft)
        self.assertGreaterEqual(canvas.create_polygon.call_count,2)
        doc["rallyPoints"]["points"].append([41.,2.,100.])
        self.source.write_text(json.dumps(doc))
        with self.assertRaisesRegex(ValueError,"rally"):
            self.build()
        doc["rallyPoints"]["points"].clear()
        doc["geoFence"]["circles"].append(dict(version=1,inclusion=False,
                                        circle=dict(center=[41.,2.],radius=10.)))
        self.source.write_text(json.dumps(doc))
        with self.assertRaises(ValueError):
            self.build()

    def test_no_overwrite_even_if_source_changes(self):
        draft = self.build()
        with self.assertRaises(FileExistsError):
            draft.save(self.source)
        self.assertEqual(self.before,self.source.read_bytes())
        with self.assertRaises(ValueError):
            draft.save(self.root/"wrong.json")
        doc = draft.document
        doc["mission"]["items"].clear()
        draft.save(self.output)
        self.assertEqual(json.loads(self.output.read_text()),draft.document)
        with self.assertRaises(FileExistsError):
            draft.save(self.output)
        self.source.write_bytes(self.before+b" ")
        with self.assertRaisesRegex(ValueError,"changed"):
            draft.save(self.root/"stale.plan")
        self.assertFalse((self.root/"stale.plan").exists())

    def test_changed_draft_rejected_without_writing(self):
        draft = self.build()
        doc = draft.document
        doc["mission"]["items"][1]["params"][2]=61.
        changed = replace(draft,_data=json.dumps(doc).encode())
        with self.assertRaisesRegex(ValueError,"changed"):
            changed.save(self.output)
        self.assertFalse(self.output.exists())
        self.assertEqual([self.source],list(self.root.iterdir()))

    def test_cli_preview_then_export_and_measurement_validation(self):
        profile = self.root/"s.json"
        self.m.save(profile)
        with self.assertRaises(FileExistsError):
            self.m.save(profile)
        self.assertEqual(self.m,builder.load_measurements(profile))
        args = ["--fence",str(self.source),"--measurements",str(profile)]
        with redirect_stdout(StringIO()) as log:
            builder.main(args)
            self.assertFalse(self.output.exists())
            builder.main(args+["--output",str(self.output)])
        self.assertIn("Local field geometry",log.getvalue())
        self.assertEqual(self.output.read_bytes(),self.build()._data)
        data = json.loads(profile.read_bytes())
        for bad in (data | {"trusted":True},data | {"survey":{}},
                    data | {"field":data["field"] | {"launch_width_m":None}}):
            profile.write_text(json.dumps(bad))
            with self.assertRaises(ValueError):
                builder.load_measurements(profile)
        profile.write_text('{"survey":1,"survey":2}')
        with self.assertRaisesRegex(ValueError,"Duplicate"):
            builder.load_measurements(profile)

    def test_removable_drive_fallback_uses_exclusive_creation(self):
        plan = self.build()
        with patch.object(builder.os,"link",side_effect=OSError(errno.ENOTSUP,"No links")):
            plan.save(self.output)
            with self.assertRaises(FileExistsError):
                plan.save(self.output)
        self.assertEqual(self.output.read_bytes(),plan._data)

    def test_terrain_choice_preserves_mission_geometry_and_legacy_measurements(self):
        profile=self.root/"legacy.json"
        self.m.save(profile)
        self.assertNotIn("terrain_glide",json.loads(profile.read_text())["field"])
        self.assertIs(builder.load_measurements(profile).field.terrain_glide,False)
        m=replace(self.m,field=replace(self.m.field,terrain_glide=True))
        terrain=self.root/"terrain.json"
        m.save(terrain)
        draft=builder.build(self.source,builder.load_measurements(terrain))
        self.assertIs(draft.settings.field.terrain_glide,True)
        self.assertEqual(self.build().document,draft.document)
        data=json.loads(terrain.read_text())
        for value in (1,"false",None):
            data["field"]["terrain_glide"]=value
            terrain.write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                builder.load_measurements(terrain)

    def test_standalone_form_load_preview_and_export(self):
        profile = self.root/"site.json"
        self.m.save(profile)
        with ExitStack() as stack:
            mocks = {}
            for name in ("Tk","StringVar","BooleanVar","Canvas","ttk.Frame","ttk.Label","ttk.Entry","ttk.Checkbutton",
                         "ttk.Notebook","ttk.Button","filedialog.askopenfilename",
                         "filedialog.asksaveasfilename","messagebox.showwarning","messagebox.showinfo"):
                mocks[name] = stack.enter_context(patch("tkinter."+name))
            mocks["StringVar"].side_effect=lambda master,value="":desktop.Variable(value)
            mocks["BooleanVar"].side_effect=lambda master,value=False:desktop.Variable(value)
            canvas = mocks["Canvas"].return_value
            canvas.winfo_width.return_value = 720
            canvas.winfo_height.return_value = 300
            mocks["filedialog.askopenfilename"].side_effect = [str(self.source),str(profile)]
            mocks["filedialog.asksaveasfilename"].return_value = str(self.output)
            def run():
                buttons = {kw["text"]:kw["command"] for _,kw in mocks["ttk.Button"].call_args_list}
                for label in ("Choose fence…","Open measurements or limits…","Preview and check","Save new plan…"):
                    buttons[label]()
            mocks["Tk"].return_value.mainloop.side_effect=run
            result = builder.show()
            mocks["messagebox.showwarning"].assert_not_called()
            self.assertEqual(result[0],self.output)
            self.assertEqual(result[1].plan,self.build().plan)
            self.assertGreater(canvas.create_oval.call_count,2)

    def test_integrated_builder_resets_approvals_and_pins_reviewed_plan(self):
        draft = self.build()
        output = draft.save(self.output)
        with patch.object(integrated,"_guidance"), patch.object(integrated,"_run") as run, \
                patch.object(builder,"show",return_value=(output,draft)):
            ui = desktop.Desktop.desktop(self)
            integrated.main()
            actions={kw["text"]:kw["command"] for _,kw in ui["ttk.Button"].call_args_list}
            mode=next(kw["variable"] for _,kw in ui["ttk.Radiobutton"].call_args_list)
            approvals=[args.kwargs["variable"] for args in ui["Checkbutton"].call_args_list]
            mode.set("hand")
            for var in approvals:
                var.set(True)
            actions["Build hand-launch plan…"]()
            self.assertEqual(mode.get(),"pilot")
            self.assertFalse(any(var.get() for var in approvals))
            actions["Check local hand-launch plan"]()
            ui["messagebox.showinfo"].assert_called_once()
            ui["messagebox.showwarning"].assert_not_called()
            self.output.write_bytes(b"changed")
            actions["Build hand-launch plan…"]()
            ui["messagebox.showwarning"].assert_called_once()
            run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
