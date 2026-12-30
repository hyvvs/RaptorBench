"""Offline flight report invariants."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import guidance_review as review
else:
    import guidance_review as review


class Report(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log=Path(tmp.name)/'sortie.jsonl'
        self.out=self.log.with_suffix('.html')
        self.rows=[dict(bridge='PRIMING',latitude=47.123456,model='private'),
                   dict(bridge='READY',sent_s=100),
                   self.row(101.,57.),self.row(101.1,None),self.row(101.2,54.)]

    def row(self,t,d):
        return dict(bridge='ACTIVE',sent_s=t,vision='tracking' if d else 'ambiguous',
                    command=dict(state='FOLLOW' if d else 'LOST',distance=d,eas=12.),
                    pose=dict(eas=11.,east=124533.1),feedback=dict(range_error_m=d-55 if d else None))

    def save(self):
        self.log.write_text(''.join(json.dumps(row)+'\n' for row in self.rows),encoding='utf-8')

    def test_active_only_and_no_locations(self):
        self.save()
        review.export(self.log,self.out,True)
        page=self.out.read_text(encoding='utf-8')
        for s in ('3 active requests','1 weak','1.50 m mean absolute','55 m goal','SYNTHETIC','Unavailable'):
            self.assertIn(s,page)
        for s in ('124533.1','47.123456','private','<script'):
            self.assertNotIn(s,page)
        with self.assertRaises(FileExistsError):
            review.export(self.log,self.out)

    def test_vertical_counts_and_relative_heights(self):
        for i,event in enumerate(self.rows[2:]):
            event['pose']['alt']=15382.+i*.25
            event['command']['altitude']=15383.+i*.25
            event['feedback']['vertical_action']=('CLIMB','HOLD','DESCEND')[i]
        self.save()
        rows,goal=review.read(self.log)
        self.assertEqual(rows[-1]['height'],.5)
        self.assertEqual(rows[-1]['requested_height'],1.5)
        page=review.render(rows,goal)
        self.assertIn('1 climb · 1 descent · 1 hold',page)
        self.assertNotIn('15382',page)
        self.rows[-1]['feedback']['vertical_action']='<img>'
        self.save()
        with self.assertRaises(ValueError):
            review.read(self.log)

    def test_discontinuous_line(self):
        self.save()
        rows,goal=review.read(self.log)
        path=review.plot(rows,[('d','blue','range')],goal).split('stroke="blue"')[0].split('<path d="')[-1]
        self.assertEqual(path.count('M'),2)
        self.assertNotIn('L',path)

    def test_empty_invalid_reversed_or_untrusted(self):
        for update in ([],[self.rows[2],self.rows[2]], [self.row(0,float('nan'))],
                       [self.rows[2]|dict(command=dict(state='<img>',distance=None))]):
            self.rows=update
            self.save()
            with self.assertRaises(ValueError):
                review.export(self.log,self.out)
            self.assertFalse(self.out.exists())
