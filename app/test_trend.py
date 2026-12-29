import unittest
if __package__:
    from .station import RangeHistory
else:
    from station import RangeHistory


class TrendTests(unittest.TestCase):
    def setUp(self):
        self.history=RangeHistory()

    def feed(self,t,r,segment=1):
        row={"elapsed_s":t,"state":"tracking","track_id":5,"segment":segment,
             "range_m":r,"near_m":r-1 if r else None,"far_m":r+1 if r else None,
             "range_trend":"Unknown","relative_range_rate_mps":None}
        self.history.apply(row)
        return row

    def test_intervals_must_separate(self):
        self.feed(0,20)
        self.feed(.25,21)
        row=self.feed(.5,22)
        self.assertEqual(row["range_trend"],"Inconclusive")
        self.assertIsNone(row["relative_range_rate_mps"])
        self.assertEqual(self.feed(.75,23)["relative_range_rate_mps"],4)

    def test_closing_and_missing_data(self):
        self.feed(0,40)
        self.feed(.25,38)
        row=self.feed(.5,36)
        self.assertEqual(row["range_trend"],"Closing")
        self.assertEqual(row["relative_range_rate_mps"],-8)
        self.feed(.75,None)
        self.assertEqual(self.feed(1,32)["range_trend"],"Unknown")

    def test_segment_and_clock_gap(self):
        self.feed(0,50)
        self.feed(.35,54)
        self.assertEqual(self.feed(.7,60,2)["range_trend"],"Unknown")
        self.feed(1,61,2)
        self.assertEqual(self.feed(1.7,66,2)["range_trend"],"Unknown")
