"""Small synthetic ROS 2 bags for an offline smoke test."""
import csv
import io
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from PIL import Image
from rosbags.rosbag2 import Writer, StoragePlugin
from rosbags.typesys import get_typestore, Stores

from field import suggest, selected, save
from inspect_run import analyze

def demo(path, mcap=False):
    s=get_typestore(Stores.ROS2_HUMBLE)
    types=s.types
    path.mkdir()
    topics={'/front':'sensor_msgs/msg/'+('CompressedImage' if mcap else 'Image'),
            '/laser':'sensor_msgs/msg/LaserScan','/orpr/trace':'std_msgs/msg/String'}
    cfg=suggest(topics)
    cfg['required']=['camera','scan']
    save(path/'profile.json',cfg)
    save(path/'run.json',{'source':'synthetic','event_bag_s':0.4})
    plugin=StoragePlugin.MCAP if mcap else StoragePlugin.SQLITE3
    with Writer(path/'bag',version=9,storage_plugin=plugin) as w:
        conns={n:w.add_connection(n,t,typestore=s) for n,t in topics.items()}
        def put(n,msg,t):
            w.write(conns[n],t,s.serialize_cdr(msg,topics[n]))
        for i in [0,1,2,4,5,6]:
            hdr=types['std_msgs/msg/Header'](types['builtin_interfaces/msg/Time'](100,i*100000000),'camera')
            t=100*10**9+i*100000000+3000000
            a=np.zeros((40,64,3),dtype=np.uint8)
            a[:]=[0,10,100]
            if i==4:
                a[20:]=255
            if mcap:
                f=io.BytesIO()
                Image.fromarray(a).save(f,format='PNG')
                msg=types[topics['/front']](hdr,'png',np.frombuffer(f.getvalue(),np.uint8))
            else:
                padded=np.pad(a.reshape(40,192),((0,0),(0,2)))
                msg=types[topics['/front']](hdr,40,64,'bgr8',0,194,padded.flatten())
            put('/front',msg,t)
            laser_hdr=types['std_msgs/msg/Header'](hdr.stamp,'laser')
            put('/laser',types[topics['/laser']](laser_hdr,-1.,1.,1.,0.,0.1,0.1,6.,
                       np.array([np.inf,1.5,0.01],np.float32),np.array([],np.float32)),t+500000)
            put('/orpr/trace',types[topics['/orpr/trace']](json.dumps({'seq':i,'source_ns':str(t-3000000),'state':'test'})),t+1000000)

class TestKit(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.runpath=self.root/'run'
    def test_both(self):
        for mcap in (False,True):
            with self.subTest(mcap=mcap):
                run=self.root/str(mcap)
                demo(run,mcap)
                out=self.root/('result'+str(mcap))
                r,bad=analyze(run,out,0.4,0.5,0.3)
                self.assertFalse(bad)
                self.assertEqual(r['header']['/front']['gaps_over_1_8x_median'],1)
                self.assertEqual(r['decoded_frames'],6)
                rows=list(csv.DictReader((out/'frames.csv').read_text(encoding='utf8').splitlines()))
                self.assertEqual(float(rows[3]['roi_y_ge250_pct']),100)
                self.assertEqual(Image.open(out/rows[0]['file']).getpixel((0,0)),(0,10,100) if mcap else (100,10,0))
                scans=list(csv.DictReader((out/'scans.csv').read_text(encoding='utf8').splitlines()))
                self.assertEqual(scans[0]['valid_count'],'1')
                self.assertEqual(np.load(out/scans[0]['file'])['ranges'][1],1.5)
                self.assertEqual(len((out/'debug.jsonl').read_text(encoding='utf8').splitlines()),6)
    def test_window(self):
        demo(self.runpath)
        r,bad=analyze(self.runpath,self.root/'s',.4,.02,.02)
        self.assertFalse(bad)
        self.assertEqual(r['decoded_frames'],1)
        with self.assertRaises(FileExistsError):
            analyze(self.runpath,self.root/'s')
        with self.assertRaises(ValueError):
            analyze(self.runpath,self.root/'bad',3)
    def test_missing(self):
        demo(self.runpath)
        p=self.runpath/'profile.json'
        cfg=json.loads(p.read_text(encoding='utf8'))
        cfg['roles']['scan']='/wrong'
        save(p,cfg)
        r,bad=analyze(self.runpath,self.root/'s')
        self.assertTrue(bad)
        self.assertEqual(r['required_missing'],['scan'])
        self.assertFalse((self.root/'s/frames').exists())
    def test_multi_cam(self):
        topics={'/one':'sensor_msgs/msg/Image','/two':'sensor_msgs/msg/CompressedImage'}
        cfg=suggest(topics)
        with self.assertRaises(ValueError):
            selected(cfg,topics)
        cfg['roles']['camera']='/one'
        self.assertEqual(selected(cfg,topics),['/one'])

if __name__=='__main__':
    if len(sys.argv)==3 and sys.argv[1]=='--demo':
        demo(Path(sys.argv[2]))
    else:
        unittest.main()
