"""Generated rays, sparse sweeps, moving contacts and offline environment review."""
from dataclasses import replace
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import numpy as np
from shapely.geometry import Point

if __package__:
    from . import environment_review as env
    from . import horizon_scan as scan
    from .test_horizon_scan import assess, fixture, ring, rays
    from .avoidance_motion import Echo, MotionMap
else:
    import environment_review as env
    import horizon_scan as scan
    from test_horizon_scan import assess, fixture, ring, rays
    from avoidance_motion import Echo, MotionMap


def example(points=((10,0,0),),tags=None,heading=0.,sweep=1):
    e=assess(fixture(points,tags))
    row=dict(seq=sweep,sweep=sweep,pose=dict(stamp=e.midpoint,yaw=heading,east=0,north=0,alt=120,
             east_mps=0,north_mps=0,climb=0),scan_mid_s=e.midpoint,sampled_sectors=e.known,
             nearest_m=e.nearest_m,environment=scan.log_fields(e,22,1))
    return json.loads(json.dumps(row))


class Measurements(unittest.TestCase):
    def test_vertical_hole_between_populated_rows_is_unknown(self):
        # All three rows are occupied at 10 m and 12 m. The outer and
        # middle witnesses at the first station are still 2.5 m apart.
        e=assess(fixture(rays([.1],[-.17,.08,.12])))
        self.assertEqual(e.known,0)
        filled=assess(fixture(rays([.1],[-.17,-.05,.08,.12])))
        self.assertGreater(filled.ranges[0],0.)

    def test_sparse_occupied_columns_do_not_bridge_angular_hole(self):
        slopes=np.arange(-.16,.161,.01)
        e=assess(fixture(rays([-2.49,2.49],slopes)))
        # At 24 m the two occupied angular cells have a gap greater than
        # 2 m. The previous fully sampled station was at 22 m.
        self.assertEqual(e.ranges[0],22.)
        filled=assess(fixture(rays([-2.49,0.,2.49],slopes)))
        self.assertEqual(filled.ranges[0],28.)

    def test_every_missing_cell_rejects_the_sector(self):
        for missing in range(6):
            keep=np.arange(6)!=missing
            col,row=np.indices((2,3))
            col,row=col.ravel()[keep],row.ravel()[keep]
            coverage=scan._spacing(row.astype(float),col*.5,col,row,2,3,24.,2.)
            self.assertFalse(coverage.any())

    def test_selected_nearest_in_each_height_band(self):
        points=[(10,0,0),(10,0,1.1),(10,0,-1.1),(12,0,7),(14,0,-7),(12,0,.4)]
        e=assess(fixture(points,[1,0,0,0,0,0]))
        self.assertEqual(e.review.points,((1000,0,-110,0),(1000,0,0,1),(1000,0,110,0)))
        self.assertEqual(e.known,0)
        self.assertEqual(e.hits[0],10.)
        self.assertEqual(e.echoes,((10.,0.),))

    def test_missing_and_tagged_do_not_give_coverage(self):
        e=assess(fixture([(0,0,0),(0,0,0),(8,0,0),(15,0,28)],[0,1,1,0]))
        fields=scan.log_fields(e,22,1)
        self.assertEqual(fields['total'],4)
        self.assertEqual(fields['nulls'],2)
        self.assertEqual(fields['tagged'],1)
        self.assertEqual(fields['samples_fru_cm_tag'],((800,0,0,1),))
        self.assertEqual(max(fields['ranges_cm']),0)
        self.assertIsNone(scan.log_fields(replace(e,review=None),22,1))

    def test_distant_support_is_not_a_map_point(self):
        e=assess(fixture(ring()))
        self.assertEqual(e.known,72)
        self.assertEqual(e.review.points,())
        self.assertEqual(scan.log_fields(e,22,1)['ranges_cm'],(2800,)*72)

    def test_archive_has_fixed_upper_bound(self):
        rng=np.random.default_rng(7)
        e=assess(fixture(rng.uniform(-15,15,size=(50000,3))))
        self.assertLessEqual(len(e.review.points),216)
        self.assertLess(len(json.dumps(scan.log_fields(e,22,1))),8192)

    def test_increasing_arrival_clock_with_reversed_midpoint(self):
        c=fixture([(10,0,0)])
        later=replace(c,received=100.1,ordinal=2,stamp_ns=1_100_000_000,delivery_s=.11)
        with self.assertRaisesRegex(ValueError,'Interrupted'):
            scan.continuity(c,later)

    def test_sudden_start_establishes_motion_after_stationary_period(self):
        tracker=MotionMap()
        for i,x in enumerate((10,10,10,10,10,10,9,8,7)):
            stamp=10+i*.1
            tracker.update(stamp,[Echo(x,3.,.05)],stamp,2.)
            if i<8:
                self.assertFalse(tracker.shadows)
        self.assertAlmostEqual(tracker.shadows[0].velocity[0],-10.)
        self.assertTrue(tracker.blocks(Point(0,3.)))

    def test_course_change_keeps_old_exclusion_for_its_lifetime(self):
        tracker=MotionMap()
        xy=[(0,4),(1,4),(2,4),(3,4),(3,3),(3,2),(3,1)]
        for i,(x,y) in enumerate(xy):
            stamp=10.+i*.1
            tracker.update(stamp,[Echo(x,y,.05)],stamp,2.)
        self.assertTrue(tracker.blocks(Point(3.,-4.)))
        self.assertTrue(tracker.blocks(Point(8.,4.)))
        tracker.update(12.4,[],12.4,2.)
        self.assertFalse(tracker.blocks(Point(8.,4.)))
        self.assertTrue(tracker.blocks(Point(3.,-4.)))

    def test_still_abstains_when_tail_is_ambiguous(self):
        tracker=MotionMap()
        for i,x in enumerate((10,10,10,10,10,10,9,8,7)):
            stamp=10+i*.1
            obs=[Echo(x,3.,.05)]
            if i==7:
                obs.append(Echo(x+.01,3.,.05))
            tracker.update(stamp,obs,stamp,2.)
        self.assertFalse(tracker.shadows)

    def test_host_time_reversal_does_not_restore_expired_forecast(self):
        tracker=MotionMap()
        tracker.update(10,[],10.2,2.)
        with self.assertRaisesRegex(ValueError,'clock'):
            tracker.update(10.1,[],10.15,2.)


class Map(unittest.TestCase):
    def setUp(self):
        directory=tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root=Path(directory.name)
        self.src=self.root/'guidance.jsonl'
        self.terrain=self.root/'terrain.csv'

    def write(self,*rows):
        self.src.write_text(''.join(json.dumps(r)+'\n' for r in rows),encoding='utf-8')

    def test_rotation_and_stationary_surface(self):
        self.write(dict(phase="Survey"),example([(10.5,-1.,2.)]),
                   example([(1.,10.5,2.)],heading=math.pi/2,sweep=3))
        data=env.read(self.src)
        self.assertEqual(data.missing,1)
        self.assertEqual(list(data.voxels),[(0,5,122)])
        self.assertEqual(data.voxels[(0,5,122)].scans,2)
        self.assertEqual(data.known,0)
        self.assertEqual(data.short,[2]*72)

    def test_position_shift_and_tag(self):
        r=example([(11.,-1.,-.1)],[2])
        r['pose'].update(stamp=r['scan_mid_s']+.1,north_mps=20.,climb=2.)
        self.write(r)
        data=env.read(self.src)
        self.assertEqual(data.tagged,1)
        cell=data.voxels[(0,4,119)]
        self.assertEqual(cell.tagged,1)
        self.assertAlmostEqual(cell.high,119.7)

    def test_reference_exact_horizontal_tile_and_absent_measurement(self):
        self.terrain.write_text('east_m,north_m,terrain_amsl_m\n.1,10.3,103.5\n')
        self.write(example([(10.1,-.2,4.),(14.,-.2,-5.)]))
        cells=list(env.read(self.src,self.terrain).cells())
        self.assertEqual(cells[0][-2:],[103.5,20.5])
        self.assertEqual(cells[1][-2:],[None,None])

    def test_duplicate_reference_rejected(self):
        self.terrain.write_text('east_m,north_m,terrain_amsl_m\n.1,10.3,103.5\n.2,10.1,107\n')
        with self.assertRaisesRegex(ValueError,'single'):
            env.terrain_file(self.terrain)

    def test_rejected_cloud_shows_reason_count_only(self):
        r=example([(11.,-1.,-.1)])
        del r['seq']
        self.write(r|dict(rejected='Cannot check <script>private</script>'))
        data=env.read(self.src)
        self.assertEqual(data.rejected,1)
        self.assertEqual(len(data.path),1)
        out=env.save(data,self.root/'result')
        self.assertNotIn('private',out.read_text(encoding="utf-8"))

    def test_legacy_log(self):
        row=example()
        del row['environment']
        self.write(row)
        review=env.read(self.src)
        self.assertFalse(review.available)
        self.assertFalse(review.voxels)
        out=env.save(review,self.root/'result')
        self.assertFalse((out.parent/'cells.ply').exists())

    def test_invalid_profiles_and_reordered_sweeps(self):
        for patch in [dict(total=-1),dict(nulls=1),dict(schema=9),dict(limit_m=15),
                      dict(ranges_cm=[2400]*72),dict(ranges_cm=[0.]*72),
                      dict(samples_fru_cm_tag=[[10,20,33333,0]])]:
            row=example()
            row['environment'].update(patch)
            self.write(row)
            with self.assertRaises(ValueError):
                env.read(self.src)
        row=example()
        self.write(row,row)
        with self.assertRaises(ValueError):
            env.read(self.src)
        row['pose']['yaw']=math.nan
        self.write(row)
        with self.assertRaises(ValueError):
            env.read(self.src)

    def test_report_and_script(self):
        row=example()
        row['command']={'detail':'</script><img src=x>'}
        self.write(row)
        out=env.save(env.read(self.src),self.root/'report')
        html=out.read_text()
        self.assertNotIn('<img src=x>',html)
        self.assertNotIn('@@DATA@@',html)
        self.assertIn('element vertex 1',(out.parent/'cells.ply').read_text())
        self.assertIn('terrain_amsl_m',(out.parent/'cells.csv').read_text())
        with self.assertRaises(FileExistsError):
            env.save(env.read(self.src),out.parent)
        if shutil.which("node"):
            js=html.split('<script>')[1].split('</script>')[0]
            fake="""
const nodes={},document={getElementById(id){
 return nodes[id]??=( {width:1000,height:500,selectedIndex:0,checked:true,
      style:{},getContext(){return {fillRect(){},fillText(){}}},addEventListener(){}} );
}};
"""
            js=fake+js+"""
for(let i=0;i<3;i++){nodes.plane.selectedIndex=i;nodes.shade.selectedIndex=i;render()}
if(!nodes.stats.textContent.includes("1 cells") || drawn.length!==1)throw Error('map');
"""
            run=subprocess.run(['node','-'],input=js,text=True,capture_output=True,timeout=10)
            self.assertEqual(run.returncode,0,run.stderr)


if __name__=='__main__':
    unittest.main()
