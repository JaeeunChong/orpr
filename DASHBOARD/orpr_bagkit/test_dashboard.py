"""Offline regressions for evidence retention and field annotations."""
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from clip_bag import clip
from field import save
from review import pack
from rosbags.rosbag2 import Reader
from test_kit import demo


class DashboardTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        with patch.dict(os.environ, ORPR_DATA=str(self.root)):
            import app
        root = patch.object(app, 'ROOT', self.root)
        root.start()
        self.addCleanup(root.stop)
        self.app = app
        self.run_path = self.root / 'mock'
        demo(self.run_path)
        save(self.run_path / 'run.json', dict(run='mock', source='synthetic'))

    def test_click_time_survives_retry(self):
        item = dict(id='case-1', run='mock', text='현장', click_ms=100403, frame_ns='100400000000')
        a = self.app.mark(item, 100410000000)
        b = self.app.mark(item, time.time_ns())
        self.assertEqual(a, b)
        self.assertEqual(a['wall_ns'], 100403000000)
        self.assertEqual(len((self.run_path/'marks.jsonl').read_text().splitlines()), 1)
        out = self.run_path / 'review_event'
        pack(self.run_path, out, at=.4, before=.1, after=.1)
        record = (out/'review.html').read_text().split('id="record" type="application/json">')[1].split('</script>')[0]
        event = next(e for e in json.loads(record)['events'] if e[1] == '현장')
        self.assertEqual(event[0], .4)
        self.assertEqual(event[4]['id'], a['id'])

    def test_notes_separate_from_field_marks(self):
        notes = [[.25, '사람의 추정', '메모', 'lane']]
        self.app.api(dict(action='notes', run='mock', notes=notes))
        self.assertEqual(self.app.api(dict(action='notes', run='mock'))['notes'], notes)
        self.assertFalse((self.run_path/'marks.jsonl').exists())
        with self.assertRaises(ValueError):
            self.app.api(dict(action='notes', run='mock', notes=[[0, '잘못된 형식']]))
        self.assertEqual(json.loads((self.run_path/'review_notes.json').read_text()), notes)

    def test_cdr_copy_both_sources(self):
        for mcap in (False, True):
            d = self.root / str(mcap)
            demo(d, mcap)
            count = clip(d, d/'selected', .1, .4, {'/front', '/laser'}, 'humble')
            with Reader(d/'bag') as src, Reader(d/'selected') as output:
                expected = [(c.topic, t, raw) for c, t, raw in src.messages()
                            if c.topic in ('/front', '/laser') and 100000000 <= t-src.start_time <= 400000000]
                self.assertEqual(count, len(expected))
                self.assertEqual(expected, [(c.topic, t, raw) for c, t, raw in output.messages()])

    def test_battery_recording(self):
        from rosbags.rosbag2 import Writer
        from rosbags.typesys import Stores, get_typestore
        import numpy as np
        from field import suggest
        from sensor_status import battery_state
        d = self.root/'battery'
        d.mkdir()
        topic, typ = '/pack', 'sensor_msgs/msg/BatteryState'
        config = suggest({topic:typ})
        config['required'] = ['battery']
        save(d/'profile.json', config)
        store = get_typestore(Stores.ROS2_HUMBLE)
        types = store.types
        empty = np.array([], np.float32)
        with Writer(d/'bag', version=9) as writer:
            conn = writer.add_connection(topic, typ, typestore=store)
            for i, level in enumerate([.72, float('nan')]):
                header = types['std_msgs/msg/Header'](types['builtin_interfaces/msg/Time'](41+i, 0), 'pack')
                msg = types[typ](header, 11.7, 32., -.8, 0., 0., 0., level, 2, 1, 3, True, empty, empty, '', '')
                writer.write(conn, (41+i)*10**9, store.serialize_cdr(msg, typ))
        self.assertIsNone(battery_state(msg)['percent'])
        pack(d, d/'review_power')
        doc = (d/'review_power/review.html').read_text()
        data = json.loads(doc.split('id="record" type="application/json">')[1].split('</script>')[0])
        self.assertEqual(data['power'][0][1]['percent'], 72.)
        self.assertEqual(data['power'][0][1]['voltage_v'], 11.7)
        self.assertIsNone(data['power'][1][1]['percent'])


    def test_marker_latency(self):
        start = time.time_ns()
        item = dict(id='m', run='mock', text='표식', click_ms=start//1000000)
        row = self.app.mark(item, start)
        self.assertLessEqual(int(row['received_ns']), int(row['saved_ns']))
        self.assertEqual(row['clock'], 'approximate browser wall')


if __name__ == '__main__':
    unittest.main()

