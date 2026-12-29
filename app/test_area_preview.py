"""Canvas drawing checks independent of a window system."""
from types import SimpleNamespace
import unittest

if __package__:
    from .area_preview import draw, _scale
else:
    from area_preview import draw, _scale


class RecordingCanvas:
    def __init__(self, width=470, height=340):
        self.items = []
        self.width = width
        self.height = height

    def winfo_width(self):
        return self.width

    def winfo_height(self):
        return self.height

    def delete(self, tag):
        if tag != "all":
            raise ValueError(tag)
        self.items.clear()

    def __getattr__(self, name):
        kind = name.removeprefix('create_')
        if kind not in ('oval', 'rectangle', 'text', 'polygon', 'line'):
            raise AttributeError(name)
        def record(*coords, **style):
            if (not coords or len(coords) % 2 or (kind=='text' and len(coords)!=2)
                    or any(not 0 <= v <= size for x,y in zip(coords[::2],coords[1::2])
                           for v,size in ((x,self.width),(y,self.height)))):
                raise AssertionError(f"Bad {kind} dimensions {coords}")
            self.items.append((kind, coords, style))
        return record

    @property
    def text(self):
        return [s['text'] for k,_,s in self.items if k=='text']


def circle(radius=250, inclusion=True):
    return SimpleNamespace(points=((1.,2.),), radius=radius, inclusion=inclusion)


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.canvas = RecordingCanvas()
        self.area = SimpleNamespace(shapes=(circle(),))

    def test_map_labels_circle_true_aspect_and_scale(self):
        draw(self.canvas,self.area)
        self.assertTrue({'N','Study area','Exclusion','Aircraft','No position','200 m'} <= set(self.canvas.text))
        x1,y1,x2,y2 = next(coords for kind,coords,_ in self.canvas.items if kind=='oval')
        self.assertAlmostEqual(x2-x1, y2-y1)
        self.assertAlmostEqual(x2-x1,192.)
        self.assertEqual(_scale(.033),.02)
        self.assertEqual(_scale(2593.),2000.)

    def test_polygon_on_antimeridian_and_exclusion_order(self):
        p = SimpleNamespace(inclusion=True,radius=None,points=(
            (15.,179.99),(15.02,179.99),(15.02,-179.99),(15.,-179.99)))
        hole = SimpleNamespace(inclusion=False,radius=25.,points=((15.01,180.),))
        draw(self.canvas,SimpleNamespace(shapes=(hole,p)),(15.01,-179.995))
        outlines = [k for k,_,s in self.canvas.items if k in ('oval','polygon') and s.get('width')==2]
        self.assertEqual(outlines,['polygon','oval'])
        self.assertIn('Position shown',self.canvas.text)

    def test_coordinates_are_north_up_and_fit_is_stable(self):
        def plot(lat,lon):
            draw(self.canvas,self.area,(lat,lon))
            ovals=[xy for k,xy,_ in self.canvas.items if k=='oval']
            return ovals[0],ovals[1][:2]
        outline,(x,y) = plot(1.,2.)
        after,(x2,y2) = plot(1.001,2.001)
        self.assertEqual(outline,after)
        self.assertGreater(x2,x)
        self.assertLess(y2,y)

    def test_out_of_bounds_position_no_clamped_marker(self):
        for pos,label in (((1.,2.01),'Position off map'), ((45.,5.),'Position outside local map')):
            draw(self.canvas,self.area,(1.,2.))
            draw(self.canvas,self.area,pos)
            self.assertIn(label,self.canvas.text)
            self.assertEqual(sum(k=='oval' for k,_,_ in self.canvas.items),2)

    def test_resize_and_clear(self):
        draw(self.canvas,self.area)
        draw(self.canvas,None)
        self.assertEqual(len(self.canvas.text),1)
        draw(RecordingCanvas(1,1),self.area)
        draw(RecordingCanvas(300,170),self.area)
        draw(RecordingCanvas(1000,620),self.area,(1.,2.))
