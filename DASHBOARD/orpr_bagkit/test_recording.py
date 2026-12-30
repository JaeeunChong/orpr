"""Synthetic storage and session tests. No hardware or ROS runtime required."""
import io
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from zipfile import ZipFile

from field import save
from recording import Growth, check_run, backup_files, write_backup
from test_kit import demo


class RecordingTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.run = self.root/'road'

    def test_sqlite_and_mcap(self):
        for ext in ('db3', 'mcap'):
            run = self.root/ext
            demo(run, ext == 'mcap')
            result = check_run(run)
            self.assertEqual(result['level'], 'ok', result)
            self.assertEqual(result['counts']['/front'], 6)
            self.assertGreater(result['size'], 0)
            self.assertEqual(result['files'], 1)

    def test_missing_segment_and_topic(self):
        demo(self.run)
        save(self.run/'profile.json', dict(roles={'camera':'/missing'}))
        result = check_run(self.run)
        self.assertEqual(result['level'], 'warn')
        self.assertEqual(result['counts']['/missing'], 0)
        next((self.run/'bag').glob('*.db3')).rename(self.run/'segment')
        self.assertIn('분할 파일 목록 불일치', check_run(self.run)['issues'])

    def test_no_metadata(self):
        self.assertEqual(check_run(self.run)['level'], 'warn')
        demo(self.run)
        (self.run/'bag/metadata.yaml').write_text('bad data')
        self.assertEqual(check_run(self.run)['level'], 'warn')

    def test_buffer_and_capacity(self):
        g = Growth(0)
        free = 10*2**30
        self.assertFalse(g.sample(1,0,free)['alerts'])
        self.assertTrue(g.sample(15,0,free)['alerts'])
        self.assertFalse(g.sample(16,1000,free)['growing'])
        self.assertTrue(g.sample(17,2000,free)['growing'])
        self.assertEqual(g.sample(22,6000,free)['seconds'], free//1000)
        self.assertTrue(g.sample(30,6000,free)['alerts'])
        self.assertIsNone(g.sample(30,6000,free)['seconds'])
        self.assertTrue(g.sample(31,8000,500)['alerts'])

    def test_backup_contents(self):
        demo(self.run)
        (self.run/'marks.jsonl').write_text('{}')
        (self.run/'unrelated.txt').write_text('test')
        if os.name!='nt':
            (self.run/'bag/link.db3').symlink_to(self.run/'unrelated.txt')
        stream = io.BytesIO()
        write_backup(stream, self.run, backup_files(self.run))
        with ZipFile(stream) as z:
            self.assertIsNone(z.testzip())
            self.assertIn('road/marks.jsonl', z.namelist())
            self.assertIn('road/bag/metadata.yaml', z.namelist())
            self.assertNotIn('road/bag/link.db3', z.namelist())
            self.assertNotIn('road/unrelated.txt', z.namelist())

    def test_stale_stop_and_sensor_warning(self):
        with patch.dict(os.environ, ORPR_DATA=str(self.root)):
            import app
        process = Mock()
        process.poll.return_value = None
        config = dict(profile=dict(roles=dict(camera='/front',scan='/laser')))
        with patch.multiple(app, ROOT=self.root, proc=process, last_run=self.run,
                            watch=process, started=time.monotonic()-11, stopping=False,
                            growth=Growth(time.monotonic()), latest={}, record_config=config,
                            catalog={}, catalog_time=0, finished=None):
            with self.assertRaises(ValueError):
                app.api(dict(action='stop',run='previous'))
            process.send_signal.assert_not_called()
            self.assertEqual(len(app.state()['health']['alerts']),2)
            app.api(dict(action='stop',run='road'))
            app.api(dict(action='stop',run='road'))
            process.send_signal.assert_called_once()
