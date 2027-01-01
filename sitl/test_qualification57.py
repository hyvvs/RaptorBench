"""Integrity checks for the 5.7 development flight archive and study."""
import unittest
if __package__:
    from . import qualification57 as q, brief57
else:
    import qualification57 as q, brief57


class Qualification(unittest.TestCase):
    def setUp(self):
        self.data=q.read(q.ARCHIVE)
        self.runs=self.data['trials']

    def test_denominators_and_pairing(self):
        s=q.summarize(self.data)
        self.assertEqual(self.data['summary'],s)
        self.assertEqual((s['attempts'],s['flight_attempts']),(167,162))
        self.assertEqual((len(s['development']['ids']),len(s['separate']['ids'])),(36,11))
        self.assertFalse(q.prior.FULL & q.CHECK)
        self.assertEqual(s['counts']['batch57b']['failed'],[59,767])
        self.assertEqual(s['counts']['retry57']['failed'],[767])
        for version in ('trial56d','trial57b'):
            self.assertEqual(s['repeated_pairs'][version]['767']['passed'],1)

    def test_log_cannot_be_reused_in_a_repeat(self):
        self.runs['retry57'][0]['ulog_sha256']=self.runs['paired57old'][0]['ulog_sha256']
        with self.assertRaisesRegex(ValueError,'reused'):
            q.validate(self.data)

    def test_missing_case_or_changed_seed(self):
        self.runs['batch57b'].pop()
        with self.assertRaisesRegex(ValueError,'case'):
            q.validate(self.data)
        self.setUp()
        self.runs['paired57old'][0]['seed']+=1
        with self.assertRaisesRegex(ValueError,'scenario'):
            q.validate(self.data)

    def test_failed_flight_must_keep_details(self):
        row=next(r for r in self.runs['batch57b'] if r['id']==59)
        row.pop('problem')
        with self.assertRaisesRegex(ValueError,'Failure detail'):
            q.validate(self.data)
        row['outcome']='PASS'
        with self.assertRaisesRegex(ValueError,'completion'):
            q.validate(self.data)

    def test_unverified_time_or_ground_response(self):
        self.runs['ground57b'][0]['takeoff']=True
        with self.assertRaisesRegex(ValueError,'ground'):
            q.validate(self.data)
        self.setUp()
        self.runs['batch57b'][0]['response57']['minimum_margin_ms']=-1
        with self.assertRaisesRegex(ValueError,'response'):
            q.validate(self.data)

    def test_incomplete_reacquisition_or_return(self):
        self.runs['retry57'][1]['interruption']['states'].pop()
        with self.assertRaisesRegex(ValueError,'interruption'):
            q.validate(self.data)
        self.setUp()
        row=next(r for r in self.runs['winds57b'] if r['mode']=='blocked_return')
        row['recovery']['no_guidance_after_rejection']=False
        with self.assertRaisesRegex(ValueError,'return'):
            q.validate(self.data)

    def test_dashboard_matches(self):
        page=brief57.render()
        self.assertEqual(page,brief57.OUTPUT.read_text(encoding='utf-8'))
        self.assertIn('61.49%',page)
        self.assertNotIn('<script',page)


if __name__=='__main__':
    unittest.main()
