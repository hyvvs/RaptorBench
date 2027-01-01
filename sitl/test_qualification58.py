"""Integrity checks for the published 5.8 flight study and the independent clock audit."""
import unittest
import numpy as np

if __package__:
    from . import brief58, clock58, grid58, qualification58 as q
else:
    import brief58, clock58, grid58, qualification58 as q


class FlightStudy(unittest.TestCase):
    def setUp(self):
        self.data=q.read(q.ARCHIVE)
        self.groups=self.data['groups']

    def test_denominators(self):
        result=q.summarize(self.data)
        self.assertEqual(self.data['summary'],result)
        self.assertEqual(result['attempts'],123)
        original=result['original']['all']
        final=[original['candidate'],result['fresh']['all']['candidate'],result['wind']]
        self.assertEqual([sum(row[k] for row in final) for k in ('attempts','passed','landed')],
                         [80,79,80])
        self.assertEqual(original['candidate']['failed'],[695])
        self.assertEqual(len(original['distance']['ids']),47)
        self.assertEqual(result['confirmations']['trial58b']['failed'],[767])
        self.assertEqual(result['clock_repeats']['passed'],3)

    def test_missing_case(self):
        self.groups['main58'].pop()
        with self.assertRaisesRegex(ValueError,'Missing case'):
            q.summarize(self.data)

    def test_reused_flight(self):
        self.groups['new58'][0]['ulog_sha256']=self.groups['base58'][0]['ulog_sha256']
        with self.assertRaisesRegex(ValueError,'reused log'):
            q.summarize(self.data)

    def test_incomplete_review(self):
        self.groups['confirm58-trial58b-1'][0]['route_review']['rejected_turns'].pop()
        with self.assertRaisesRegex(ValueError,'Incomplete turn review'):
            q.summarize(self.data)

    def test_inconsistent_measurements(self):
        self.groups['new58'][0]['qualified_s']=1000
        with self.assertRaisesRegex(ValueError,'Incomplete paired evidence'):
            q.summarize(self.data)

    def test_expired_review(self):
        self.data['timings']['busy58']['maxima']['elapsed_ns']=q.deadline58.LIMIT+1
        with self.assertRaisesRegex(ValueError,'Missing deadline evidence'):
            q.summarize(self.data)

    def test_exercises(self):
        result=grid58.compare()
        self.assertEqual(result['outcomes'],dict(PASS_to_PASS=4416,FAIL_to_FAIL=84))
        self.assertEqual([result['reserved'],result['reserved_passes']],[900,878])

    def test_dashboard(self):
        page=brief58.render()
        self.assertEqual(brief58.OUTPUT.read_text(encoding='utf-8'),page)
        self.assertIn('79 of 80',page)
        self.assertIn('Invalid vehicle_local_position clock',page)
        self.assertNotIn('<script',page.lower())
        self.assertNotIn('5.6 error',page)


class ClockAudit(unittest.TestCase):
    def check_times(self,stamps,start=40):
        data=dict(timestamp=np.array(stamps,dtype=np.uint64),
                  timestamp_sample=np.arange(len(stamps))*10,
                  x=np.full(len(stamps),np.nan))
        return clock58.inspect_times(data,start)

    def test_diagnose_conflict_before_last_window(self):
        rows,prior=self.check_times([10,10,20,30,40,50])
        self.assertEqual(prior,3)
        self.assertEqual(rows,[dict(publication_us=10,sample_us=[0,10],different=['timestamp_sample'])])

    def test_no_ambiguous_interpolation_anchor_or_missing_coverage(self):
        for stamps in ([10,30,30,40,50],[30,40,40,50],[30,40,50,50],[40,50],[10,20]):
            with self.subTest(stamps=stamps),self.assertRaisesRegex(ValueError,'approach'):
                self.check_times(stamps)

    def test_reversed_sample_never_ignored(self):
        with self.assertRaisesRegex(ValueError,'reversed'):
            self.check_times([10,5,20,30,40,50])
