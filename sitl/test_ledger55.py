"""Audit checkpoint and reconciliation checks without running a vehicle."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parent.resolve()))
import ledger55 as ledger
from replay55 import available
from results55 import flat
from sweep55 import manifest, write


class Checkpoint(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.expanded = self.root/'expanded'
        self.archive = self.root/'archive'
        self.scenes = self.root/'scenes'
        self.views = self.root/'views'
        self.scenes.mkdir()
        self.views.mkdir()
        self.cases = manifest()
        for case in self.cases[245:345]:
            write(self.scenes/f"case-{case['id']:03d}.json", self.image(case))

    def image(self, case, view_hash=None):
        return dict(case_id=case['id'], profile=dict(seed=case['seed']),
                    geometry='PX4 samples' if view_hash else 'synthetic path',
                    views_sha256=view_hash, detector_passes_per_frame=1,
                    requested=1, rendered=1, dropped=0)

    def case(self, i, **extra):
        folder = self.expanded/f'case-{i:03d}'
        (folder/'trial').mkdir(parents=True)
        record = dict(case=self.cases[i-1], outcome='FAIL', problem='interrupted',
                      px4_sha256='e'*64, ulog_sha256=f'{i:064x}', **extra)
        write(folder/'record.json', record)
        return folder

    def save(self):
        return ledger.checkpoint(self.archive, self.expanded, self.views, self.scenes)

    def test_partial_roundtrip(self):
        for i in range(346, 370):
            self.case(i)
        self.assertFalse(self.save())
        self.case(370)
        self.assertEqual(self.save(), {'FAIL':25})
        new = self.root/'review'
        with self.assertRaises(FileNotFoundError):
            ledger.restore(self.archive, new)
        self.assertFalse(new.exists())
        self.assertEqual(ledger.restore(self.archive, new, partial=True), {'FAIL':25})
        with self.assertRaises(FileExistsError):
            ledger.restore(self.archive, new, partial=True)
        result = ledger.load(new/'expanded/case-347/record.json')
        self.assertEqual(result['problem'], 'interrupted')
        self.assertEqual(ledger.checkpoint(self.archive, new/'expanded', new/'views', new/'scenes'),
                         {'FAIL':25})
        self.assertTrue(flat(result['case'], result)['planned_fault'])
        self.assertIsNone(flat(result['case'], result)['verified_fault'])
        result['problem'] = 'edited'
        write(self.expanded/'case-347/record.json', result)
        with self.assertRaisesRegex(ValueError,'Refusing to replace'):
            self.save()

    def test_require_matched_replay(self):
        case = self.cases[650]
        folder = self.case(651)
        raw = folder/'trial/views.json'
        write(raw, [[0.1, [12, 0, 0]]])
        record = ledger.load(folder/'record.json')
        sha = ledger.digest(raw)
        record['views.json_sha256'] = sha
        write(folder/'record.json', record)
        self.assertIsNone(ledger.collect(case, self.expanded, self.views))
        path = self.views/'case-651.json'
        write(path, self.image(case, 'changed'))
        with self.assertRaises(ValueError):
            ledger.collect(case, self.expanded, self.views)
        write(path, self.image(case, sha))
        self.assertEqual(len(ledger.collect(case, self.expanded, self.views)['samples']), 1)
        raw.write_text('[]')
        with self.assertRaisesRegex(ValueError,'Raw views changed'):
            ledger.collect(case, self.expanded, self.views)

    def test_watch_complete_records_out_of_order(self):
        self.case(652)
        with patch('replay55.time.sleep', side_effect=lambda _:self.case(651)) as sleep:
            ids = [row['id'] for row in available(self.cases[650:652], self.expanded, 1)]
        self.assertEqual(ids, [652,651])
        sleep.assert_called_once()

    def test_block_boundaries(self):
        ids = [row['id'] for _, batch in ledger.blocks() for row in batch]
        self.assertEqual(ids, list(range(46,901)))
