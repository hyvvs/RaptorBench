"""Stationary synthetic checkerboard geometry only. No aircraft or camera required."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest
from unittest.mock import patch
import numpy as np
if __package__:
    from . import calibrate_pair as cp
else:
    import calibrate_pair as cp
try:
    import cv2 as cv
except ImportError:
    cv=None


def poses():
    k=np.array([[520.,0,319.5],[0,520.,239.5],[0.,0.,1.]])
    rng=np.random.default_rng(2026)
    xyz=cp._points(.020)
    pairs=[]
    for i in range(35):
        angles=rng.uniform(-.45,.45,3)
        pos=np.array([(i%5-2)*.053-.045,(i//5-3)*.033-.05,.52+rng.uniform(-.07,.06)])
        pair=[cv.projectPoints(xyz,angles,pos-[x,0,0],k,np.zeros(5))[0] for x in (0.,.062)]
        if all(np.min(p)>=0 and np.all(p<[640,480]) for p in pair):
            pairs.append(pair)
    return pairs


class BoardTests(unittest.TestCase):
    def test_board_dimensions_and_overwrite(self):
        with TemporaryDirectory() as folder:
            p=Path(folder)/"test.svg"
            cp.save_board(p)
            svg=p.read_text()
            self.assertEqual(svg.count('width="20"'),35)
            with self.assertRaises(FileExistsError):cp.save_board(p)

    def test_legacy_flat_calibration(self):
        with TemporaryDirectory() as folder:
            p=Path(folder)/"rig.json"
            rig=cp.Rig(640,480,500,.062,2,100,1,True,True,"left_right")
            p.write_text(json.dumps(cp.asdict(rig)))
            self.assertEqual(cp.load_rig(p),rig)


@unittest.skipIf(cv is None,"OpenCV required")
class PairTests(unittest.TestCase):
    def test_known_baseline_and_roundtrip(self):
        with TemporaryDirectory() as folder:
            p=Path(folder)/"calibration.json"
            with patch.object(cp,"scan_folder",return_value=(poses(),(640,480))):
                data=cp.calibrate_folder(folder,p,20,62,True)
            self.assertGreaterEqual(data["checks"]["held_out_pairs"],4)
            self.assertAlmostEqual(data["rig"]["baseline_m"],.062,places=4)
            rig=cp.load_rig(p)
            self.assertAlmostEqual(rig.rig.focal_px,520,delta=.5)
            a=np.random.default_rng(1).integers(0,255,(480,640,3),np.uint8)
            l,r=rig.split(np.hstack((a,np.roll(a,-20,axis=1))))
            estimate=rig.estimate(l,r,(269,189,369,289))
            self.assertAlmostEqual(estimate.range_m,.062*520/20,delta=.02)
            with self.assertRaises(ValueError):rig.split(a)
            with self.assertRaises(FileExistsError):cp.calibrate_folder(folder,p,20,62,True)

    def test_reject_reversed_spacing_duplicates_sync(self):
        pairs=poses()
        for points,sync,spacing,reason in (
            (pairs,False,62,"synchronized"),
            (pairs,True,85,"spacing"),
            ([p[::-1] for p in pairs],True,62,"left-first"),
            (pairs[:5],True,62,"distinct"),
            ([pairs[0]]*25,True,62,"distinct")):
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError,reason):
                cp.fit(points,(640,480),20,spacing,sync)

    def test_photos_and_board_detection(self):
        with TemporaryDirectory() as folder:
            board=255*((np.indices((7,10)).sum(axis=0)%2).astype(np.uint8))
            board=np.pad(np.repeat(np.repeat(board,22,axis=1),22,axis=0),25,constant_values=255)
            pair=np.hstack((board,board))
            for i in range(2):cv.imwrite(str(Path(folder)/f"{i}.png"),pair)
            with patch.object(cp,"MIN_PAIRS",2):
                pairs,size=cp.scan_folder(folder)
            self.assertEqual(size,(270,204))
            self.assertEqual(len(pairs),2)

    def test_entire_photo_pipeline(self):
        # Ray-consistent pinhole views from 35 different board poses.
        board=255*((np.indices((7,10)).sum(axis=0)%2).astype(np.uint8))
        board=np.pad(np.repeat(np.repeat(board,48,axis=1),48,axis=0),48,constant_values=255)
        inner=np.float32([[95.5,95.5],[479.5,95.5],[95.5,335.5],[479.5,335.5]])
        def draw(corners):
            m=cv.getPerspectiveTransform(inner,corners[[0,8,45,53],0,:])
            return cv.GaussianBlur(cv.warpPerspective(board,m,(640,480),borderValue=127),(5,5),.85)
        with TemporaryDirectory() as d:
            folder=Path(d)
            for i,(l,r) in enumerate(poses()):
                cv.imwrite(str(folder/f'{i:02d}.png'),np.hstack((draw(l),draw(r))))
            path=folder/"checked.json"
            data=cp.calibrate_folder(folder,path,20,62,True)
            self.assertLess(data["checks"]["vertical_p95_px"],1)
            self.assertAlmostEqual(cp.load_rig(path).rig.baseline_m,.062,delta=.003)

    def test_invalid_profiles(self):
        with self.assertRaises(ValueError):cp.RectifiedRig(dict(format="other"))
        with self.assertRaises(ValueError):cp.RectifiedRig(dict(format=cp.FORMAT,rig={}))


if __name__=="__main__":unittest.main()
