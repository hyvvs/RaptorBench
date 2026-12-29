"""Synthetic local maps only. No stream, aircraft or uploaded mission."""
import math
import unittest

if __package__:
    from .field_area import Area, Shape
    from .search_geometry import build, verify_turns
    from .transects import _inverse
else:
    from field_area import Area, Shape
    from search_geometry import build, verify_turns
    from transects import _inverse


ORIGIN = (43.,12.)
local = _inverse(ORIGIN)


def rectangle(x0,y0,x1,y1,inside=False):
    return Shape(inside,tuple(local(x,y) for x,y in
                             [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]))


def circle(r):
    return Shape(True,(ORIGIN,),r)


def rounded(pair):
    return tuple(round(x,7) for x in pair)


class SearchGeometryTests(unittest.TestCase):
    def assert_geometry(self,area,home,takeoff,result,radius,margin):
        path = (rounded(home),rounded(takeoff),*result.points,rounded(home))
        self.assertEqual(len(result.turns),len(path)-2)
        self.assertEqual(result.turns,verify_turns(area,path,margin,radius))
        self.assertIn(result.axis,("E–W","N–S"))
        self.assertGreaterEqual(result.passes,2)
        self.assertGreaterEqual(result.skipped,0)
        self.assertGreater(result.passes_m,0)
        self.assertLessEqual(result.passes_m,result.length_m)
        self.assertEqual(path,tuple(map(rounded,path)))
        area.check_route(path,margin)
        projected = [area._project(p,"Waypoint") for p in path]
        lengths = [math.dist(a,b) for a,b in zip(projected,projected[1:])]
        self.assertAlmostEqual(result.length_m,sum(lengths[:-1]),6)
        self.assertAlmostEqual(result.home_chord_m,lengths[-1],6)
        trims = [0]+[t.trim_m for t in result.turns]+[0]
        for i,length in enumerate(lengths):
            self.assertLess(trims[i]+trims[i+1],length)
        # Independently sample the actual tangent circle, rather than only
        # trusting that the validator accepted each candidate triangle.
        for i,t in enumerate(result.turns,1):
            self.assertEqual(t.index,i)
            self.assertLessEqual(abs(t.angle_deg),135.0001)
            a,b,c = projected[i-1:i+2]
            alpha = math.radians(t.angle_deg)
            p,q = area._project(t.entry,"Tangent"),area._project(t.exit,"Tangent")
            self.assertAlmostEqual(math.dist(p,b),t.trim_m,5)
            self.assertAlmostEqual(math.dist(q,b),t.trim_m,5)
            theta = math.atan2(b[1]-a[1],b[0]-a[0])
            normal = theta+math.copysign(math.pi/2,alpha)
            x,y = p[0]+radius*math.cos(normal),p[1]+radius*math.sin(normal)
            for n in range(25):
                angle=normal+alpha*n/24
                pt=(x-radius*math.cos(angle),y-radius*math.sin(angle))
                self.assertGreater(area._clearance(pt),margin)
            self.assertLess(math.dist(pt,q),.0001)

    def test_round_fence_deterministic(self):
        area=Area((circle(500),))
        h,t=local(0,0),local(120,0)
        result=build(area,h,t,100,15,35)
        self.assertEqual(result,build(area,h,t,100,15,35))
        self.assert_geometry(area,h,t,result,35,15)
        self.assertGreaterEqual(result.passes,6)

    def test_mapped_exclusions_and_reachable_grid_on_either_side(self):
        area=Area((rectangle(-600,-600,600,600,True),
                   rectangle(-450,-300,-200,300),
                   Shape(False,(local(235,0),),80)))
        h,t=local(-180,-100),local(-180,100)
        result=build(area,h,t,110,15,32)
        self.assert_geometry(area,h,t,result,32,15)
        xs=[area._project(x,"Waypoint")[0] for x in result.points]
        # Map coordinates are relative to the southwest boundary vertex.
        self.assertLess(min(xs),140)
        self.assertGreater(max(xs),1000)

    def test_concave_inclusion(self):
        shape=Shape(True,tuple(local(*p) for p in
                    [(-700,-550),(700,-550),(700,80),(100,80),(100,550),(-700,550)]))
        area=Area((shape,))
        h,t=local(-200,-50),local(-200,120)
        result=build(area,h,t,105,19,30)
        self.assert_geometry(area,h,t,result,30,19)

    def test_unreachable_side_counted_never_crossed(self):
        # Before map margins there are two 20 m end gaps.
        area=Area((rectangle(-450,-450,450,450,True),
                   rectangle(-22,-430,22,430)))
        h,t=local(-180,-100),local(-180,100)
        result=build(area,h,t,110,15,32)
        self.assertGreaterEqual(result.skipped,result.passes)
        self.assertTrue(all(area._project(x,"point")[0]<450-22 for x in result.points))
        self.assert_geometry(area,h,t,result,32,15)

    def test_point_budget_reports_missing_passes(self):
        area=Area((rectangle(-600,-600,600,600,True),))
        h,t=local(-180,-100),local(-180,100)
        result=build(area,h,t,110,15,32,max_points=6)
        self.assertLessEqual(len(result.points),6)
        self.assertGreater(result.skipped,0)
        self.assert_geometry(area,h,t,result,32,15)

    def test_length_budget_includes_return(self):
        area=Area((circle(500),))
        h,t=local(0,0),local(100,0)
        full=build(area,h,t,100,15,35)
        brief=build(area,h,t,100,15,35,budget_m=5000)
        self.assertLess(brief.passes,full.passes)
        self.assertGreater(brief.skipped,0)
        self.assertLessEqual(brief.length_m+brief.home_chord_m,5000)
        self.assert_geometry(area,h,t,brief,35,15)
        for limit in (True,0,1,math.inf,math.nan):
            with self.assertRaises(ValueError):
                build(area,h,t,100,15,35,budget_m=limit)

    def test_pitch_narrower_than_diameter(self):
        area=Area((circle(320),))
        h,t=local(0,0),local(105,0)
        result=build(area,h,t,40,15,35)
        self.assert_geometry(area,h,t,result,35,15)
        self.assertGreater(result.passes,6)

    def test_antimeridian_is_local(self):
        origin=(44.,179.999)
        area=Area((Shape(True,(origin,),450),))
        h,t=origin,_inverse(origin)(120,0)
        result=build(area,h,t,105,15,30)
        self.assert_geometry(area,h,t,result,30,15)
        self.assertTrue(any(lon<0 for _,lon in result.points))
        self.assertTrue(any(lon>0 for _,lon in result.points))
        self.assertLess(result.length_m,20000)

    def test_reject_corner_cut_even_when_chords_pass(self):
        # A hole close to the ideal 90 degree tangent fillet at the origin.
        area=Area((circle(300),Shape(False,(local(-15,15),),3)))
        route=[local(-140,0),ORIGIN,local(0,130)]
        area.check_route(route,4)
        with self.assertRaisesRegex(ValueError,"turn space"):
            verify_turns(area,route,4,50)

    def test_reject_overlapping_turns_and_reversal(self):
        area=Area((circle(300),))
        route=[local(-140,0),ORIGIN,local(0,80),local(-140,80)]
        area.check_route(route,4)
        with self.assertRaisesRegex(ValueError,"turn space"):
            verify_turns(area,route,4,50)
        self.assertEqual(len(verify_turns(area,route,4,30)),2)
        with self.assertRaisesRegex(ValueError,"turn space"):
            verify_turns(area,[local(-140,0),ORIGIN,local(-85,0)],4,20)

    def test_refuse_tiny_fence_unusable_entry_or_grid(self):
        area=Area((circle(300),))
        h,t=ORIGIN,local(100,0)
        blocked=Area((circle(300),Shape(False,(local(50,0),),10)))
        for args in [(area,h,t,80,10,200),(area,h,h,90,10,20),
                     (area,local(299,0),t,90,10,20),(blocked,h,t,90,10,20),
                     (area,h,t,.01,10,25),(area,h,t,700,10,25)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                build(*args)

    def test_numeric_inputs(self):
        area=Area((circle(300),))
        h,t=ORIGIN,local(100,0)
        for invalid in [True,None,-1,0,math.nan,math.inf,1e100]:
            for i in range(3):
                settings=[80,10,20]
                settings[i]=invalid
                with self.assertRaises(ValueError):
                    build(area,h,t,*settings)
        for cap in (True,3,7.5,63):
            with self.assertRaises(ValueError):
                build(area,h,t,80,10,20,max_points=cap)
