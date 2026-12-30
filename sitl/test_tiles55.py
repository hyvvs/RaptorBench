import unittest
import numpy as np
from unittest.mock import Mock
if __package__:
    from .tiles55 import TiledDetector
else:
    from tiles55 import TiledDetector


class TestImages(unittest.TestCase):
    def test_merge_and_translate(self):
        det=Mock()
        det.predict.side_effect=[[dict(box=(60,60,74,71),score=.4)],[],[],[],
                                 [dict(box=(20,20,34,31),score=.7),
                                  dict(box=(0,12,10,20),score=.96)]]
        tile=TiledDetector(det)
        self.assertEqual(tile.predict(np.zeros((100,100,3),np.uint8),7.),
                         [dict(box=(60,60,74,71),score=.7)])
        self.assertEqual(det.predict.call_count,5)
        for args,_ in det.predict.call_args_list:
            self.assertEqual(args[1],7.)

    def test_no_hits(self):
        det=Mock()
        det.predict.return_value=[]
        self.assertFalse(TiledDetector(det).predict(np.zeros((99,91,3),np.uint8),8.))

    def test_separate_boxes(self):
        det=Mock()
        det.predict.side_effect=[[],[dict(box=(5,3,14,9),score=.8)],[],[],
                                 [dict(box=(5,3,14,9),score=.7)]]
        hits=TiledDetector(det).predict(np.zeros((100,100,3),np.uint8),6.)
        self.assertEqual([x['box'] for x in hits],[(5,3,14,9),(45,43,54,49)])
