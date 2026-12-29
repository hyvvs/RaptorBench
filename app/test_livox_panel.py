"""Desktop diagnostic tests without a display or attached devices."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import livox_panel as panel
    from .test_area_preview import RecordingCanvas
else:
    import livox_panel as panel
    from test_area_preview import RecordingCanvas


def result(distance=11.,missing=0,invalid=0,uncertain=0):
    return SimpleNamespace(ranges=(distance,)*(72-missing)+(None,)*missing,
                           nearest_m=distance,count=1122,ordinal=88,
                           uncertain=uncertain,invalid=invalid)


class Monitor(unittest.TestCase):
    def test_form(self):
        reader,limit=panel.settings(" /livox/lidar ","frame","27","8,4")
        self.assertEqual(limit,8.4)
        self.assertEqual((reader.topic,reader.frame_id,reader.lidar_id),("/livox/lidar","frame",27))
        with self.assertRaises(ValueError):
            reader.snapshot()
        for device,threshold in [("","9"),("-1","9"),("256","4"),("2","0"),
                                 ("1",""),("0","nan"),("0","46"),("0","inf")]:
            with self.assertRaises(ValueError):
                panel.settings("/topic","frame",device,threshold)

    def test_proposal_through_live_form(self):
        if __package__:
            from .test_livox_map import GroundMap
        else:
            from test_livox_map import GroundMap
        from dataclasses import replace
        sample=GroundMap()
        sample.setUp()
        self.addCleanup(sample.doCleanups)
        form={k:str(v).replace(".",",") for k,v in sample.args.items()}
        feed=SimpleNamespace(snapshot=lambda:sample.scan)
        result=panel.snapshot_proposal(feed,sample.source,form)
        self.assertEqual(result.count,1)
        self.assertFalse(sample.output.exists())
        with self.assertRaisesRegex(ValueError,"five surveyed"):
            panel.snapshot_proposal(feed,sample.source,form|{"lon":"nan"})
        sample.scan=replace(sample.scan,received=sample.scan.received-1)
        with self.assertRaisesRegex(ValueError,"expired"):
            panel.snapshot_proposal(feed,sample.source,form)

    def test_message(self):
        value,details,text,warn=panel.describe(result(),9)
        self.assertEqual(value,"11.00 m")
        self.assertFalse(warn)
        self.assertIn("1,122",details)
        for readings in [result(9),result(0),result(None,72),result(missing=1),
                         result(invalid=1),result(uncertain=1)]:
            self.assertTrue(panel.describe(readings,9)[-1])
        for bad in [float("nan"),-1,float("inf")]:
            with self.assertRaises(ValueError):
                panel.describe(result(bad),9)

    def test_radial_view(self):
        canvas=RecordingCanvas(450,450)
        panel.render(canvas)
        self.assertIn("Waiting for live data",canvas.text)
        values=[None]*72
        for i,d in [(0,9),(18,15),(36,20),(54,45),(55,68)]:
            values[i]=d
        panel.render(canvas,values,10)
        dots=[(coords,style) for k,coords,style in canvas.items if k=="oval" and style.get("fill")]
        self.assertEqual(len(dots),4)
        points=[((a+c)/2,(b+d)/2) for (a,b,c,d),_ in dots]
        self.assertLess(points[0][1],225)
        self.assertGreater(points[1][0],225)
        self.assertGreater(points[2][1],225)
        self.assertLess(points[3][0],225)
        self.assertEqual(dots[0][1]["fill"],panel.NEAR)
        self.assertEqual(dots[1][1]["fill"],panel.HIT)
        self.assertEqual(sum(k=="line" and s["fill"]==panel.UNKNOWN for k,_,s in canvas.items),67)
        panel.render(canvas)
        self.assertNotIn(panel.NEAR,[s.get("fill") for _,_,s in canvas.items])

    def test_no_connection_on_launch(self):
        with patch("tkinter.Tk") as root,patch("tkinter.Frame"),patch("tkinter.Label"), \
             patch("tkinter.Canvas"),patch("tkinter.ttk.Frame"),patch("tkinter.ttk.Style"), \
             patch("tkinter.ttk.Button"),patch("tkinter.ttk.Label"),patch("tkinter.ttk.Entry"), \
             patch("tkinter.ttk.Separator"),patch.object(panel,"ROSFeed") as subscribe:
            panel.main()
            root.return_value.mainloop.assert_called_once()
            subscribe.assert_not_called()


if __name__=="__main__":
    unittest.main()
