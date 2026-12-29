"""Desktop navigation and practice-to-report integration, without devices."""
import csv
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
if __package__:
    from . import home, example_study, behaviour, study_report
else:
    import home, example_study, behaviour, study_report


class HomeTests(unittest.TestCase):
    def test_navigation(self):
        names = [name for _,rows in home.PANELS for name,_ in rows]
        self.assertEqual(len(names),len(set(names)))
        self.assertEqual(set(names),set(home.TOOLS)|set(home.PAGES))
        for title in home.TOOLS:
            executable, script = home.launch(title, set())
            self.assertTrue(Path(executable).is_file())
            self.assertTrue(Path(script).is_file())
            self.assertEqual(Path(script).parent,home.APP)
        for title, path in home.PAGES.items():
            if title != "Project guide" or home.APP.name == "app":
                self.assertTrue(path.is_file(),path)

    def test_installation(self):
        with tempfile.TemporaryDirectory() as work, patch.object(home, "ENV",Path(work)/".venv"):
            for full in (False, True):
                create, install = home.install_commands(full)
                self.assertEqual(create[1:3],["-m","venv"])
                self.assertEqual(create[3],str(home.ENV))
                self.assertEqual(install[0],str(home.environment_python()))
                self.assertTrue(Path(install[-1]).is_file())
                self.assertEqual(Path(install[-1]).name,"requirements.txt" if full else "requirements-bench.txt")

    def test_no_hardware_or_models_required_for_practice(self):
        for title in ("Behaviour journal","Study report","Practice study"):
            self.assertEqual(len(home.launch(title,set(home.PACKAGE))),2)
        for title in ("Field recorder","PX4 survey"):
            with self.assertRaisesRegex(ValueError,"Ultralytics"):
                home.launch(title,{"ultralytics"})
        with self.assertRaisesRegex(ValueError,"Shapely"):
            home.launch("Survey lines",{"shapely"})

    def test_practice_to_report(self):
        with tempfile.TemporaryDirectory() as work:
            log, _ = example_study.make_example(work,video=False)
            book=behaviour.Journal(log)
            book.save(behaviour.Entry(1,0,47,"","Straight motion"))
            book.save(behaviour.Entry(2,60,107,"","Turn"))
            page=study_report.export(book.output)
            self.assertIn("Straight motion",page.read_text(encoding="utf-8"))
            with page.with_name("study_summary.csv").open(encoding="utf-8-sig") as file:
                total=next(row for row in csv.DictReader(file) if row["level"]=="overall")
                self.assertEqual(total["sightings"],"2")
                self.assertAlmostEqual(float(total["reviewed_s"]),94/12,places=5)
