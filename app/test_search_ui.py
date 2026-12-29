"""Form validation and planning preview without a window system."""
import json
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

if __package__:
    from . import search
    from .test_area_preview import RecordingCanvas
    from .test_search_plan import SETTINGS,sample
else:
    import search
    from test_area_preview import RecordingCanvas
    from test_search_plan import SETTINGS,sample

class SearchUI(unittest.TestCase):
    def setUp(self):
        work=tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root=Path(work.name)
        self.data={k:str(v) for k,v in SETTINGS.items()}
        self.data.update({k:"" for k,_ in search.LIMITS})
        self.path=self.root/"search.json"

    def test_preview_and_form(self):
        data=sample()
        path=self.root/"input.plan"
        path.write_text(json.dumps(data))
        plan=search.search_plan.make(path,**search.inputs(self.data,search.PLAN))
        lines=search.view_lines(plan)
        self.assertEqual(lines[0],(plan.home,plan.takeoff))
        self.assertIn("omitted",search.summary(plan))
        canvas=RecordingCanvas()
        search.area_preview.draw(canvas,plan.area,passes=lines,connected=True)
        self.assertIn("Launch and search only",canvas.text)
        self.assertIn("Home",canvas.text)
        self.assertEqual(len([s for kind,coords,s in canvas.items if s.get("arrow")]),len(lines))

    def test_save_reload(self):
        search.save_profile(self.path,self.data)
        self.assertEqual(search.load_profile(self.path),self.data)
        with self.assertRaises(FileExistsError):
            search.save_profile(self.path,self.data)
        self.data.update({k:"1,2" for k,_ in search.LIMITS})
        full=self.path.with_name("limits.json")
        search.save_profile(full,self.data)
        self.assertEqual(search.inputs(search.load_profile(full),search.LIMITS)["trigger_m"],1.2)

    def test_reject_bad_profile(self):
        for diff in [dict(radius_m="inf"),dict(bearing_deg="360"),dict(budget_m=""),
                     dict(speed_limit_mps="20"),dict(other=True)]:
            self.path.write_text(json.dumps(self.data|diff))
            with self.assertRaises(ValueError):
                search.load_profile(self.path)

    def test_open_never_connects(self):
        with patch("tkinter.Tk") as root,patch("tkinter.Canvas"),patch("tkinter.Label"),patch("tkinter.Frame"), \
             patch("tkinter.StringVar"),patch("tkinter.Text"),patch("tkinter.ttk.Style"), \
             patch("tkinter.ttk.Notebook"),patch("tkinter.ttk.Frame"),patch("tkinter.ttk.Button"), \
             patch("tkinter.ttk.Label"),patch("tkinter.ttk.Checkbutton"),patch("tkinter.ttk.Entry"),patch("tkinter.ttk.Combobox"), \
             patch.object(search.search_watch,"Session") as session,patch.object(search.subprocess,"Popen") as run:
            search.main()
            root.return_value.mainloop.assert_called_once()
            session.assert_not_called()
            run.assert_not_called()
