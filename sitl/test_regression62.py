"""Exercise the batching and restart paths without launching PX4."""
from contextlib import ExitStack, redirect_stdout
import hashlib
import io
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import regression62 as runner
else:
    import regression62 as runner

campaign, speed = runner.campaign, runner.speed_audit


class Manifest(unittest.TestCase):
    def test_complete_ordered_manifest(self):
        cases = runner.manifest()
        self.assertEqual(len(cases), 45)
        for i, c in enumerate(cases, 1):
            self.assertEqual((c['wind'], c['mode'], c['repetition']),
                             (campaign.PROFILES[((i-1)//3)%5], list(campaign.MODES)[(i-1)%3],
                              (i-1)//15+1))
        self.assertEqual(hashlib.sha256(runner.encode(cases)).hexdigest(),
                         '57f6f2ea750a08de14c5b6ddb5298a83f793cc8765e36c100965dcc61a665905')


@unittest.skipUnless(shutil.which('zstd'), 'Packed regression batches need zstd')
class Batches(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.out = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        self.build = self.out/'build'
        self.starts = []
        self.original = []
        self.failed = set()
        self.interrupt = None
        self.complete = False
        stack.enter_context(redirect_stdout(io.StringIO()))
        stack.enter_context(patch.object(campaign, 'launch', self.fake_launch))
        stack.enter_context(patch.object(campaign, 'evaluate', self.fake_evaluate))
        stack.enter_context(patch.object(campaign, 'read', self.fake_read))
        stack.enter_context(patch.object(speed, 'inspect_case', self.fake_inspect))
        digest = runner.digest
        stack.enter_context(patch.object(runner, 'digest',
                                        lambda p: runner.BUILD if p == self.build/'bin/px4' else digest(p)))
        for d in ('expanded', 'cross1', 'cross2', 'cross3'):
            (self.out/d).mkdir()
            (self.out/d/'control').write_text('untouched')

    def fake_launch(self, build, base, cases, instance, jobs):
        self.assertEqual((build, instance, jobs), (self.build, 18, 9))
        expected = runner.manifest()
        for local, case in enumerate(cases, 1):
            index = expected.index(case)+1
            self.starts.append(index)
            folder = base/f'case-{local:02d}'
            log = folder/'trial-test/log/session/test.ulg'
            log.parent.mkdir(parents=True)
            log.write_bytes(f'test case {index}'.encode())
            runner.save(folder/'run.json', dict(case, exit_code=int(index in self.failed)))
            (folder/'console.log').write_text('controlled failure')
        if self.interrupt == len(self.starts):
            raise InterruptedError('after launch')

    def fake_read(self, trial, require_precision):
        self.assertTrue(require_precision)
        log = trial/'log/session/test.ulg'
        i = int(log.read_text().split()[-1])
        return dict(ulog_sha256=runner.digest(log), scenario=runner.manifest()[i-1]['mode'],
                    mission_validation='PASS', start_to_disarm_s=230.+i,
                    speed_before_contact=dict(down_mps=.65+i/1000),
                    contact=[1.00049+i*.00001, 2.00049], stop=[7.00049, 3.00049],
                    slide_m=6.)

    def fake_evaluate(self, trial, case, recheck):
        self.assertTrue(recheck)
        f = self.fake_read(trial, True)
        row = dict(case, ulog_sha256=f['ulog_sha256'], armed=True)
        if case['exit_code']:
            row.update(outcome='INCOMPLETE')
        else:
            row.update(flight=f, outcome='PASS', last_phase='LANDED AND DISARMED')
        self.original.append(row)
        return row

    def fake_inspect(self, folder, row):
        # The inspection step runs on original, uncompressed ULogs.
        if not self.complete:
            self.assertEqual(runner.digest(folder/'trial-test/log/session/test.ulg'), row['ulog_sha256'])
        return dict(count=100+row['repetition'], below=0, above=0)

    def test_rebuild_unbatched_results_and_resume(self):
        self.failed = {17, 45}
        self.interrupt = 18
        with self.assertRaises(InterruptedError):
            runner.run(self.out, self.build)
        base = self.out/'regression'
        self.assertEqual(len(list(base.glob('case-*'))), 9)
        self.assertFalse((base/'report.json').exists())
        self.assertFalse((self.out/'speed.json').exists())
        report, speeds = runner.run(self.out, self.build, resume=True)
        self.complete = True
        self.assertEqual(report, campaign.aggregate(self.original))
        self.assertEqual(speeds, speed.audit(base))
        self.assertEqual(report['mission_passes'], 43)
        self.assertFalse(speeds['all_in_bounds'])
        self.assertEqual([r['case'] for r in speeds['cases'] if r['outcome'] != 'PASS'], [17, 45])
        self.assertEqual(len(list(base.glob('case-*/trial*/log/*/*.ulg.zst'))), 45)
        self.assertFalse(list(base.rglob('*.ulg')))
        self.assertEqual(runner.run(self.out, self.build, resume=True), (report, speeds))
        self.assertEqual(self.starts, list(range(1, 46)))
        for d in ('expanded', 'cross1', 'cross2', 'cross3'):
            self.assertEqual([p.name for p in (self.out/d).iterdir()], ['control'])

    def test_changed_log_cannot_be_accepted_on_resume(self):
        self.interrupt = 18
        with self.assertRaises(InterruptedError):
            runner.run(self.out, self.build)
        one, two = sorted((self.out/'regression').glob('case-*/trial*/log/*/*.ulg.zst'))[:2]
        shutil.copyfile(one, two)
        with self.assertRaisesRegex(ValueError, 'Compressed log mismatch'):
            runner.run(self.out, self.build, resume=True)
        self.assertEqual(len(self.starts), 18)

    def test_failed_compression_keeps_original(self):
        log = self.out/'trial-test/log/session/one.ulg'
        log.parent.mkdir(parents=True)
        log.write_bytes(b'correct')
        with self.assertRaisesRegex(ValueError, 'Changed PX4 log'):
            runner.pack(self.out, '0'*64)
        self.assertEqual(log.read_bytes(), b'correct')

    def test_pending_launch_is_never_overwritten(self):
        self.interrupt = 9
        with self.assertRaises(InterruptedError):
            runner.run(self.out, self.build)
        (self.out/'regression/.batches/01/case-06/run.json').unlink()
        with self.assertRaisesRegex(ValueError, 'Interrupted launch'):
            runner.run(self.out, self.build, resume=True)
        self.assertEqual(len(self.starts), 9)


if __name__ == '__main__':
    unittest.main()
