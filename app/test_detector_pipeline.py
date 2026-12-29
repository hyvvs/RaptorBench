"""Integration with an untrained local YOLO checkpoint. No downloaded weights or devices."""
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

BUILD = """
from ultralytics import YOLO
from pathlib import Path
m = YOLO('yolo11n.yaml', verbose=False)
names = dict(m.model.names)
names[3] = 'practice_raptor'
names[17] = 'Raptor two'
m.model.names = names
m.save(Path("local.pt"))
"""
CHECK = """
from pathlib import Path
import numpy as np
from perception import Analyzer
import model_catalog
import model_picker
entry = model_catalog.inspect_model(Path("local.pt"))
assert entry.labels[3]=='practice_raptor'
assert 'Raptor two' in model_picker.display_labels(entry)
for klass in [3,17]:
    selected=entry.select(klass)
    analyzer=Analyzer(selection=selected)
    assert analyzer.class_id==klass
    for frame in (0,1):
        output=analyzer.process(np.zeros((220,304,3),dtype='uint8'),frame/10)
        assert output.state in ('searching','tracking','lost','ambiguous'),output
    analyzer.reset()
"""

@unittest.skipUnless(all(importlib.util.find_spec(m) for m in ['ultralytics','torch','torchvision','lap']),
                     'Full install needed for local YOLO inference test')
class DetectorTests(unittest.TestCase):
    def test_native_labels_and_inference(self):
        with tempfile.TemporaryDirectory() as work:
            folder=str(Path(__file__).resolve().parent)
            env=dict(os.environ,YOLO_CONFIG_DIR=work,YOLO_OFFLINE="true",YOLO_VERBOSE="false",
                     YOLO_AUTOINSTALL="false",MPLCONFIGDIR=work,OMP_NUM_THREADS="2",
                     PYTHONPATH=os.pathsep.join([folder,os.environ.get("PYTHONPATH","")]))
            for script in [BUILD,CHECK]:
                result=subprocess.run([sys.executable,'-c',script],cwd=work,env=env,timeout=120,
                                      capture_output=True,text=True,errors="replace")
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)

if __name__=="__main__":
    unittest.main()
