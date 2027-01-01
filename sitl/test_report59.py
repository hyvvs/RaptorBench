"""Cross-check the exported 5.9 report against the three independent archives."""
import csv
from html.parser import HTMLParser
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parent))
import brief59 as report
from brief59 import main, extra, early
import grid59


class Tables(HTMLParser):
    def __init__(self):
        super().__init__()
        self.tables=[]
        self.ids=set()
        self.anchors=set()

    def handle_starttag(self,tag,attrs):
        attr=dict(attrs)
        if 'id' in attr:
            self.ids.add(attr['id'])
        if tag=='a':
            self.anchors.add(attr['href'])
        if tag=='table':
            self.tables.append([])
        elif tag=='tr':
            self.tables[-1].append(0)
        elif tag in ('th','td'):
            self.tables[-1][-1]+=1


class PublishedStudy(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows=main.load_rows(main.DEFAULT)
        cls.followup=main.read(extra.EXTRA)
        cls.earlier=main.read(early.ARCHIVE)
        cls.summary=main.verify(main.DEFAULT)

    def test_all_attempts_are_accounted_for(self):
        s=self.summary
        self.assertEqual((s['attempts'],s['flight_attempts'],s['ground_attempts'],s['logs']),
                         (900,725,175,900))
        self.assertEqual(s['passed']+len(s['failed']),900)
        self.assertEqual(s['flight_passes']+s['failed_after_landing'],s['landed'])
        self.assertEqual(sum(r['recovered'] for r in self.rows
                             if r['outcome']=='PASS' and r['range_mae_m'] is not None),
                         s['recoveries'])
        with (main.DEFAULT/'results59.csv').open(newline='') as f:
            failures=[int(r['id']) for r in csv.DictReader(f) if r['outcome']!='PASS']
        self.assertEqual(failures,s['failed'])
        report.different_runs(self.rows,self.followup,self.earlier)

    def test_warning_trial_cannot_reuse_campaign_log(self):
        trials=self.earlier['attempts']
        first=dict(trials[0],ulog_sha256=self.rows[0]['ulog_sha256'])
        with self.assertRaisesRegex(ValueError,'repeated'):
            report.different_runs(self.rows,self.followup,dict(self.earlier,attempts=[first,*trials[1:]]))

    def test_independent_comparisons(self):
        d=self.followup
        self.assertEqual(extra.summarize(d,main.read(main.DEFAULT/'summary.json')),d['summary'])
        self.assertEqual(early.summarized(self.earlier),self.earlier['summary'])
        self.assertEqual(d['summary']['wind']['all']['standard']['paired_flights'],30)
        self.assertEqual(len(d['summary']['wind']['all']['fresh']['ids']),15)
        self.assertEqual(grid59.compare()['attempts'],4500)

    def test_html_report_matches_archives(self):
        html=report.render()
        self.assertEqual(report.OUTPUT.read_text(encoding='utf-8'),html)
        parser=Tables()
        parser.feed(html)
        parser.close()
        self.assertEqual([len(t)-1 for t in parser.tables],
                         [3,4,6,6,len(main.sweep55.GROUPS),8,len(self.summary['failed'])])
        self.assertTrue(all(len(set(t))==1 for t in parser.tables))
        self.assertEqual(parser.anchors,{'#'+target for target in parser.ids})


if __name__=='__main__':
    unittest.main()
