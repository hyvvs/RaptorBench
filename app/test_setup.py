import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from .station import Settings, save_profile, read_profile
else:
    from station import Settings, save_profile, read_profile


class ProfileTests(unittest.TestCase):
    def test_roundtrip(self):
        with TemporaryDirectory() as work:
            folder=Path(work).resolve()
            path=folder/"check.json"
            settings=Settings(1, folder/"det.pt", folder/"species.pt",
                              folder/"cal.json", 85.75, folder/"private")
            save_profile(path,settings)
            self.assertNotIn("private",path.read_text())
            restored=read_profile(path)
            self.assertEqual(restored, Settings(1,settings.detector,settings.classifier,
                                                settings.calibration,85.75))
            with self.assertRaises(FileExistsError):
                save_profile(path,settings)

    def test_no_minimum_or_model_needed(self):
        with TemporaryDirectory() as work:
            path=Path(work)/"setup.json"
            save_profile(path,Settings(0))
            self.assertEqual(read_profile(path),Settings(0))

    def test_untrusted_setup_shape(self):
        with TemporaryDirectory() as work:
            path=Path(work)/"setup.json"
            save_profile(path,Settings(0))
            original=json.loads(path.read_text())
            for key,value in (("minimum_m",-5),("minimum_m","1"),("camera",True),
                              ("camera","video.mp4"),("classifier","unknown.pt"),
                              ("detector",{}),("output","anything")):
                path.write_text(json.dumps({**original, key:value}))
                with self.assertRaises(ValueError):read_profile(path)
