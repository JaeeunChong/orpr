"""Integration checks for Hanyang Finals. No ROS nodes, serial ports or motor commands."""
import json
import tempfile
from pathlib import Path
import unittest
import numpy as np
from rosbags.rosbag2 import Writer, StoragePlugin
from rosbags.typesys import get_typestore, Stores
from field import save, suggest
from finals import EXPECTED, STATUS, MOTOR, parse_status, motor_message
from review import pack


class FinalsTest(unittest.TestCase):
    def test_modes(self):
        v = parse_status('preview todo | steer=90 speed=90')
        self.assertTrue(v['preview'])
        self.assertNotIn('send_ok', v)
        self.assertFalse(parse_status('waiting_camera | steer=90 speed=90')['preview'])
        self.assertEqual(motor_message([91, 99])['speed_ros'], 99)
        with self.assertRaises(ValueError):
            parse_status('invalid')
        with self.assertRaises(ValueError):
            motor_message([])

    def test_mapping(self):
        self.assertNotIn('vehicle', suggest({'/scan': 'sensor_msgs/msg/LaserScan'}))
        profile = suggest(dict(EXPECTED.values()))
        self.assertEqual(profile['lidar_front_deg'], 180)
        self.assertEqual(profile['roles']['finals_status'], STATUS)
        self.assertEqual(profile['roles']['cmd_requested'], MOTOR)

    def test_bags(self):
        for plugin in (StoragePlugin.MCAP, StoragePlugin.SQLITE3):
            with tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                generate(root, plugin)
                out = root/'review_all'
                pack(root, out)
                html = (out/'review.html').read_text()
                data = json.loads(html.split('id="record" type="application/json">')[1].split('</script>')[0])
                self.assertTrue(data['traces'][0][1]['preview'])
                self.assertEqual(data['traces'][1][1]['state'], 'lane')
                self.assertEqual(data['commands'][0][2]['steer_ros'], 96)
                self.assertNotIn('steer_sent', data['traces'][1][1])
                self.assertEqual(data['scans'][0][2], [0., -1., 0., 2.])
                self.assertEqual((out/'sectors.csv').read_text().splitlines()[1].split(',')[4], '2.0')


def generate(root, plugin=StoragePlugin.SQLITE3):
    store = get_typestore(Stores.ROS2_HUMBLE)
    T = store.types
    topics = dict(EXPECTED.values())
    save(root/'profile.json', suggest(topics))
    save(root/'run.json', {'source':'synthetic'})
    with Writer(root/'bag', version=9, storage_plugin=plugin) as w:
        connections = {n:w.add_connection(n, typ, typestore=store) for n,typ in topics.items()}
        def write(n, value, offset):
            w.write(connections[n], 100000000000+offset, store.serialize_cdr(value, topics[n]))
        hdr = T['std_msgs/msg/Header'](T['builtin_interfaces/msg/Time'](100,0),'laser')
        write('/camera/image_raw', T[topics['/camera/image_raw']](hdr,4,6,'bgr8',0,18,np.zeros(72,np.uint8)),0)
        write('/scan', T[topics['/scan']](hdr,0.,np.pi,np.pi,0.,.1,.1,6.,np.array([1.,2.],np.float32),np.array([],np.float32)),1)
        write(STATUS, T[topics[STATUS]]('preview todo | steer=90 speed=90'),2)
        write(STATUS, T[topics[STATUS]]('lane | steer=96 speed=99'),100000000)
        layout = T['std_msgs/msg/MultiArrayLayout']([],0)
        write(MOTOR, T[topics[MOTOR]](layout,np.array([96,99],np.int16)),100000001)

