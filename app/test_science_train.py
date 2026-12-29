"""The lightweight suite checks data preparation without downloading or training."""
import json
from pathlib import Path
import tempfile
import unittest

from PIL import Image

if __package__:
    from . import science_train as train
else:
    import science_train as train


class TrainingData(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.input = self.root/"birds"
        self.output = self.root/"scratch"
        self.input.mkdir()
        (self.input/"classes.txt").write_text("hawk\neagle\n",encoding="utf-8")
        for i,split in enumerate(("train","val")):
            for j,cls in enumerate(("feeding","perching")):
                image = Image.new("RGB",(32,32),(20,30*i,60*j))
                for path in (self.input/split/cls/"photo.png",
                             self.input/"images"/split/f"{j}.png"):
                    path.parent.mkdir(parents=True,exist_ok=True)
                    image.save(path)
                label = self.input/"labels"/split/f"{j}.txt"
                label.parent.mkdir(parents=True,exist_ok=True)
                label.write_text(f"{j} 0.5 0.5 0.3 0.3\n")

    def test_detector_has_isolated_clean_config(self):
        (self.input/"birds.yaml").write_text("download: injected command")
        config,names,counts = train.prepare(self.input,self.output,"detect")
        self.assertEqual(names,["hawk","eagle"])
        self.assertNotIn("download",json.loads(config.read_text()))
        self.assertEqual(counts["val"]["per_class"],{"eagle":1,"hawk":1})
        self.assertEqual((config.parent/"labels"/"train"/"0.txt").read_bytes(),
                         (self.input/"labels"/"train"/"0.txt").read_bytes())

    def test_behaviour_classes_match(self):
        source = self.root/"crops"
        source.mkdir()
        for split in ("train","val"):
            (self.input/split).rename(source/split)
        dataset,labels,counts = train.prepare(source,self.output,"classify")
        self.assertEqual(labels,["feeding","perching"])
        self.assertEqual(counts["train"]["images"],2)
        self.assertTrue((dataset/"val"/"perching"/"photo.png").is_file())
        (source/"val"/"unseen").mkdir()
        with self.assertRaisesRegex(ValueError,"identical"):
            train.prepare(source,self.root/"second","classify")

    def test_reject_duplicate_and_unlabelled_data(self):
        folder = self.input/"images"
        sample = folder/"val"/"1.png"
        sample.write_bytes((folder/"train"/"0.png").read_bytes())
        with self.assertRaisesRegex(ValueError,"Duplicate"):
            train.prepare(self.input,self.output,"detect")
        (self.input/"labels"/"train"/"0.txt").unlink()
        with self.assertRaisesRegex(ValueError,"Missing label"):
            train.prepare(self.input,self.root/"other","detect")

    def test_reject_bad_boxes(self):
        for line in ("4 0.1 0.2 0.1 0.2","1 NaN .1 .1 .1","1 0 0 .1 .1","1 .3 .2 -.1 .2","1 0 0"):
            bad = self.root/"bad.txt"
            bad.write_text(line)
            with self.assertRaisesRegex(ValueError,"Invalid YOLO box"):
                list(train._boxes(bad,2))

    def test_require_explicit_output_and_checkpoint_for_validation(self):
        with self.assertRaisesRegex(ValueError,"trusted"):
            train.run("detect",self.input,self.output)
        with self.assertRaisesRegex(ValueError,"outside"):
            train.run("detect",self.input,self.input/"training",epochs=1)
        self.assertFalse(self.output.exists())


if __name__=="__main__":
    unittest.main()
