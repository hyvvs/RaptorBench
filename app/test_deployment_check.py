"""Read-only deployment report, mocked platform and local fixture files."""
from contextlib import redirect_stdout
from dataclasses import asdict
from io import StringIO
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import deployment_check as dc, station, station_preset, test_field_plan
    from .model_catalog import Selection,file_digest
    from .test_local_guidance import limits
    from .test_scene_warning import RIG
else:
    import deployment_check as dc, station, station_preset, test_field_plan
    from model_catalog import Selection,file_digest
    from test_local_guidance import limits
    from test_scene_warning import RIG


def by_name(report):
    return {entry["name"]:entry["status"] for entry in report["checks"]}


class TestDeployment(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.bridge = self.root/"lib/raptor_px4/raptor_px4_bridge"
        self.bridge.parent.mkdir(parents=True)
        self.bridge.write_bytes(b'\x7fELF\x02\x01\x01'+bytes(9)+b'\x03\x00\x3e\x00'+bytes(44))
        self.bridge.chmod(0o700)
        for package in dc.PACKAGES:
            marker = self.root/"share/ament_index/resource_index/packages"/package
            marker.parent.mkdir(parents=True,exist_ok=True)
            marker.touch()
        settings = dict(AMENT_PREFIX_PATH=str(self.root),ROS_DISTRO="humble",ROS_VERSION="2",DISPLAY="synthetic")
        saved = patch.dict(os.environ,settings)
        saved.start()
        self.addCleanup(saved.stop)

    def test_elf_arch_and_permissions_without_execution(self):
        with patch.object(dc.platform,"machine",return_value="x86_64"):
            self.assertTrue(dc._bridge(self.bridge))
            self.bridge.chmod(0o600)
            self.assertFalse(dc._bridge(self.bridge))
            self.bridge.chmod(0o700)
        with patch.object(dc.platform,"machine",return_value="aarch64"):
            self.assertFalse(dc._bridge(self.bridge))
            self.bridge.write_text("#!/bin/sh\nexit 0")
            self.assertFalse(dc._bridge(self.bridge))
        self.assertFalse(dc._device(self.bridge))

    def test_missing_and_complete_overlay(self):
        with patch.object(dc,"_module",return_value=True),patch.object(dc.platform,"machine",return_value="x86_64"), \
             patch.object(dc.shutil,"which",return_value="synthetic"),patch("subprocess.Popen") as popen:
            host = by_name(dc.report())
            self.assertEqual(host["ROS · px4_msgs"],"pass")
            self.assertEqual(host["Installed PX4 bridge"],"pass")
            self.assertEqual(host["Station files"],"review")
            os.environ["AMENT_PREFIX_PATH"]=""
            os.environ["ROS_DISTRO"]="some_other_release"
            bad = by_name(dc.report())
            self.assertTrue(all(bad[key]=="missing" for key in
                                ("ROS · px4_msgs","ROS 2 Humble","Installed PX4 bridge")))
            popen.assert_not_called()

    def test_json_and_error_privacy(self):
        path = self.root/"private-site.json"
        path.write_text("{}")
        output = StringIO()
        with redirect_stdout(output):
            self.assertEqual(dc.main(["--station",str(path),"--json"]),1)
        result = json.loads(output.getvalue())
        self.assertEqual(by_name(result)["Station files"],"missing")
        self.assertNotIn(str(path),dc.summary(result))
        self.assertNotIn("private-site",output.getvalue())

    def test_station_data_and_hash_verification(self):
        model = self.root/"model.pt"
        model.write_bytes(b"fixture")
        sel = Selection(model,file_digest(model),"detect",14,"eagle")
        cal = self.root/"stereo.json"
        cal.write_text(json.dumps(asdict(RIG)))
        cfg = station.Settings(99999,model,selection=sel,calibration=cal,minimum=2.,desired=6.)
        profile = self.root/"camera.json"
        station.save_profile(profile,cfg)
        plan = self.root/"field.plan"
        plan.write_text(json.dumps(test_field_plan.document()))
        opts = dict(camera=profile,fence=plan,output=self.root,bridge=self.bridge,
                    port="/dev/fictional",sysid="1",topic="/livox/lidar",frame="front",
                    lidar_id="7",desired="6",minimum="2")
        files = {k:file_digest(opts[k]) for k in station_preset.FILES}
        files["calibration"] = file_digest(cal)
        preset = self.root/"settings.json"
        station_preset.save(preset,opts,files,sel,limits(),field=test_field_plan.site())
        with patch.object(dc.platform,"machine",return_value="x86_64"), \
             patch("subprocess.Popen") as popen:
            review = by_name(dc.report(preset))
            self.assertEqual(review["Station files"],"pass")
            self.assertEqual(review["Station bridge"],"pass")
            self.assertEqual(review["Recording directory"],"pass")
            self.assertEqual(review["MAVLink port"],"missing")
            self.assertEqual(review["Camera node"],"missing")
            model.write_bytes(b"different")
            self.assertEqual(by_name(dc.report(preset))["Station files"],"missing")
            popen.assert_not_called()

    @unittest.skipUnless(shutil.which("bash"),"Bash required")
    def test_helper_syntax_and_existing_workspace_guard(self):
        helper = Path(__file__).with_name("build_bridge.sh")
        subprocess.run(["bash","-n",str(helper)],check=True)
        result = subprocess.run(["bash",str(helper),str(self.root)],text=True,capture_output=True)
        self.assertEqual(result.returncode,2)
        self.assertIn("untouched",result.stderr)
        self.assertFalse((self.root/"src").exists())


if __name__ == "__main__":
    unittest.main()
