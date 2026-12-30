"""Camera, offline measurement, negative controls and held-out annotation tests."""
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

if __package__:
    from . import vision55 as v
else:
    import vision55 as v


class Stub:
    """The test controls the detector output without loading a checkpoint."""
    digest = '2'*64
    label = 'bird'

    def __init__(self, boxes=()):
        self.hits = [dict(box=box,score=.91,label=self.label) for box in boxes]

    def predict(self, frame, time_s):
        return self.hits


class Camera(unittest.TestCase):
    def test_seed_and_time(self):
        for seed in (-1,True,3.2):
            with self.assertRaises(ValueError):
                v.profile(seed)
        for t in (math.inf,math.nan,-.2):
            with self.assertRaises(ValueError):
                v.observe((50,1,1),t,5)
        for key in ('behaviour','environment','weather','challenge'):
            self.assertEqual(len({v.profile(i)[key] for i in range(100)}),8)

    def test_no_geometry_after_loss(self):
        for xyz,t,seed,state in (((-1.,0,0),0.,0,'searching'),
                                 ((25.,60,0),0.,0,'searching'),
                                 ((35.,0,0),.3,5,'searching'),
                                 ((35.,0,0),.4,4,'ambiguous')):
            m=v.observe(xyz,t,seed)
            self.assertEqual(m['state'],state)
            for name in ('xyz','distance_m','near_m','far_m','confidence'):
                self.assertIsNone(m[name])
        self.assertTrue(v.observe((35.,0,0),.3,5)['dropped'])
        self.assertGreater(v.observe((35.,0,0),.5,3)['delay_s'],.35)

    def test_degradation_changes_range_without_replacing_reference(self):
        xyz=(55.,3.,1.)
        m=v.observe(xyz,.3,0)
        self.assertEqual(m, v.observe(xyz,.3,0))
        self.assertNotEqual(m['distance_m'], math.hypot(*xyz))
        self.assertAlmostEqual(m['distance_m'], math.hypot(*m['xyz']))
        self.assertLess(m['near_m'], m['distance_m'])
        self.assertGreater(m['far_m'], m['distance_m'])

    def test_projection_and_bidirectional_match(self):
        a,b,labels=v.render((38.,0.,0.), .4, 0)
        box=labels[0]['box']
        dx,score=v.correlate(a,b,box)
        self.assertAlmostEqual(dx,v.BASELINE*v.FOCAL/38.,delta=.35)
        self.assertGreaterEqual(score,.88)
        self.assertIsNone(v.correlate(a,a,box))
        self.assertIsNone(v.correlate(a,np.zeros_like(b),box))
        self.assertIsNone(v.correlate(a,b,(0,1,100,60)))
        # Only the selected detector output can enable a measured range.
        self.assertEqual(v.detect((38.,0.,0.),.4,0,Stub())['state'],'searching')
        self.assertEqual(v.detect((38.,0.,0.),.4,0,Stub([box,box]))['state'],'ambiguous')
        self.assertEqual(v.detect((38.,0.,0.),.4,0,Stub([box]))['state'],'tracking')

    def test_audit_has_no_model_fallback_and_records_empty_coverage(self):
        samples = [(i/10,(38.,0.,0.)) for i in range(7)]
        a=v.audit(0,frames=4,samples=samples)
        b=v.audit(0,frames=4,samples=samples,model=Stub())
        self.assertEqual(a['stereo_sha256'],b['stereo_sha256'])
        self.assertIsNone(a['yolo'])
        self.assertEqual(b['yolo']['misses'],4)
        self.assertEqual(b['yolo']['recall'],0.)
        self.assertIsNone(b['yolo']['precision'])
        self.assertEqual(b['yolo']['stereo']['estimates'],0)
        self.assertIsNone(b['yolo']['identity_switches'])
        self.assertGreater(b['reference_crop_stereo']['estimates'],0)
        self.assertEqual(b['yolo']['inference_calls'],4)
        with self.assertRaises(ValueError):
            v.audit(0,samples=[samples[0],samples[0]])
        with self.assertRaises(ValueError):
            v.audit(0,samples=[])
        json.dumps(b,allow_nan=False)

    def test_missing_and_negative_frames(self):
        dropped=v.audit(5,samples=[(.3,(40.,0.,0.))],model=Stub())
        self.assertEqual(dropped['dropped'],1)
        self.assertIsNone(dropped['stereo_sha256'])
        self.assertEqual(dropped['yolo']['inference_calls'],0)
        self.assertIsNone(dropped['yolo']['recall'])
        empty=v.audit(0,samples=[(.1,None)],model=Stub([(50,50,80,74)]))
        self.assertEqual(empty['yolo']['false_detections'],1)
        self.assertIsNone(empty['yolo']['recall'])
        self.assertEqual(empty['yolo']['negative_frames'],1)

    def test_one_to_one_pairing_and_identity_loss(self):
        box=(1,1,20,20)
        truth=lambda k:[dict(box=box,id=k,label='bird')]
        hits=Stub([box]).hits
        self.assertEqual(len(v._matches(hits*2,truth(2))),1)
        score=v._Score()
        for seq in [truth(1),truth(2),[],truth(2)]:
            score.step(hits,seq)
        summary=score.summary()
        self.assertEqual(summary['identity_switches'],1)
        self.assertEqual(summary['linked_transitions'],1)
        self.assertEqual(summary['same_id_after_gap'],1)
        self.assertEqual(summary['false_detections'],1)
        self.assertEqual(summary['precision'],.75)


class Clip(unittest.TestCase):
    def setUp(self):
        folder=TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root=Path(folder.name)
        self.path=self.root/'sensor.avi'
        self.labels=self.root/'truth.json'
        writer=cv2.VideoWriter(str(self.path),cv2.VideoWriter_fourcc(*'MJPG'),
                               10.,(v.WIDTH,v.HEIGHT))
        self.assertTrue(writer.isOpened())
        try:
            frame,_,truth=v.render((18.,0.,-.6),.2,0)
            self.box=truth[0]['box']
            for _ in range(3):
                writer.write(frame)
        finally:
            writer.release()

    def test_annotations_and_missing_labels(self):
        annotations=[dict(frame=0,birds=[dict(id=7,box=self.box,label='bird')]),
                     dict(frame=2,birds=[])]
        self.labels.write_text(json.dumps(annotations))
        report=v.audit_clip(self.path,Stub([self.box]),annotations=self.labels)
        self.assertEqual(report['frames'],3)
        self.assertEqual(report['evidence']['frames'],2)
        self.assertEqual(report['evidence']['selected_precision'],.5)
        self.assertEqual(report['evidence']['selected_recall'],1.)
        self.assertIsNone(v.audit_clip(self.path,Stub())['evidence'])
        with self.assertRaises(ValueError):
            v.audit_clip(self.path,Stub(),frames=2,annotations=self.labels)

    def test_bad_labels(self):
        for rows in ([dict(frame=0,birds=[])]*2,
                     [dict(frame=0,birds=[dict(id=1,label='bird',box=[0,0,1,9999])])],
                     [dict(frame=0,birds=[dict(id=1,label='bird',box=[0,0,10,10],
                                               range_m=math.nan)])]):
            self.labels.write_text(json.dumps(rows))
            with self.assertRaises(ValueError):
                v.audit_clip(self.path,Stub(),annotations=self.labels)

    def test_station_stereo_on_recorded_pair(self):
        # A textured plane with a known eight-pixel shift isolates the actual
        # station estimator and file decoder from any detector errors.
        pair=self.root/'stereo.avi'
        calibration=self.root/'calibration.json'
        calibration.write_text(json.dumps(dict(width=128,height=96,focal_px=120.,
            baseline_m=.32,min_disparity_px=1,max_disparity_px=16,error_px=.5,
            layout='left_right',rectified=True,synchronized=True)))
        writer=cv2.VideoWriter(str(pair),cv2.VideoWriter_fourcc(*'MJPG'),10.,(256,96))
        self.assertTrue(writer.isOpened())
        try:
            left=np.random.default_rng(42).integers(0,256,(96,128,3),dtype=np.uint8)
            right=np.zeros_like(left)
            right[:,:-8]=left[:,8:]
            writer.write(np.hstack((left,right)))
        finally:
            writer.release()
        box=[38,25,98,71]
        self.labels.write_text(json.dumps([dict(frame=0,birds=[
            dict(id=0,label='bird',box=box,range_m=4.8)])]))
        report=v.audit_clip(pair,Stub([box]),annotations=self.labels,calibration=calibration)
        self.assertEqual(report['stereo_estimates'],1)
        evidence=report['evidence']
        self.assertEqual(evidence['range_coverage'],1.)
        self.assertEqual(evidence['stereo']['within_app_envelope'],1.)
        self.assertLess(evidence['stereo']['mae_m'],.13)

    @unittest.skipUnless(os.environ.get('RAPTOR_TEST_TRUSTED_MODEL'),
                         'Optional trusted local YOLO checkpoint')
    def test_local_checkpoint_and_recording(self):
        model=v.load_model(os.environ['RAPTOR_TEST_TRUSTED_MODEL'],
                           os.environ.get('RAPTOR_TEST_BIRD_LABEL','bird'))
        report=v.audit_clip(self.path,model)
        self.assertEqual(report['frames'],3)
        self.assertIsNone(report['evidence'])
        self.assertEqual(report['model_sha256'],model.digest)
        rendered=v.audit(0,frames=2,model=model)
        self.assertEqual(rendered['yolo']['inference_calls'],2)
        self.assertEqual(rendered['yolo']['objects'],2)
        self.assertEqual(rendered['yolo']['sha256'],report['model_sha256'])
