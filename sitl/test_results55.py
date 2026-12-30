import sys
import unittest
from pathlib import Path
from xml.etree import ElementTree

sys.path.insert(0,str(Path(__file__).parent.resolve()))
import overview55, results55 as result, sweep55, replay55


class Results(unittest.TestCase):
    def test_denominators(self):
        rows=[dict(**c,outcome='FAIL',problem='failure',landed=False,ulog_sha256=None)
              for c in sweep55.manifest()]
        rows[0]['landed']=True
        rows[350]['outcome']='PASS'
        summary=result.summarize(rows,'hash')
        self.assertEqual(summary['passed'],1)
        self.assertEqual(summary['landed'],1)
        self.assertEqual(summary['ground_passes'],1)
        self.assertEqual(summary['flight_passes'],0)
        self.assertEqual(len(summary['failures']['failure']),899)
        self.assertEqual(summary['available_measurements']['range_mae_m'],{'n':0})
        ElementTree.fromstring(overview55.render(summary,rows))
        with self.assertRaises(ValueError):
            overview55.render(summary,rows[:-1])
        with self.assertRaises(ValueError):
            result.summarize(rows[:-1],'hash')

    def test_missing_audit(self):
        cases=sweep55.manifest()
        for i in [51,376]:
            with self.assertRaises(ValueError):
                result.flat(cases[i],dict(outcome='PASS'))

    def test_stats(self):
        self.assertEqual(result.stats([dict(x=0),dict(x=None),dict(x=3),{}],'x'),
                         dict(n=2,mean=1.5,min=0,max=3,p95=3))
        with self.assertRaises(ValueError):
            result.stats([dict(x=float('inf'))],'x')

    def test_image_counts(self):
        stereo=dict(estimates=0)
        metrics=dict(frames=2,objects=4,detections=0,matched=0,false_detections=0,
                     misses=4,linked_transitions=0,identity_switches=None,stereo=stereo)
        row=dict(profile=dict(weather=1,environment=2,challenge=4,behaviour=1),requested=3,
                 rendered=2,dropped=1,delayed=0,reference_crop_stereo=stereo,
                 yolo=dict(**metrics,sha256='model',label='bird'),contrast_baseline=metrics)
        r=replay55.combine([row,row])
        self.assertIsNone(r['yolo']['precision'])
        self.assertEqual(r['yolo']['recall'],0.)
        self.assertEqual(r['yolo']['misses'],8)
        with self.assertRaises(ValueError):
            replay55.combine([dict(row,requested=5)])
