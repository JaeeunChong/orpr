from pathlib import Path
import json,unittest,tempfile
from review import pack
from test_kit import demo
from field import save
from unpack_case import unpack
class TestReview(unittest.TestCase):
    def test_both_exports(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t)
            for mcap in (False,True):
                src=root/('mcap' if mcap else 'db')
                demo(src,mcap)
                save(src/'run.json',{'notes':'</script>주행','source':'synthetic'})
                for at in (None,0.4):
                    out=src/('all' if at is None else 'event')
                    pack(src,out,at)
                    h=(out/'review.html').read_text(encoding='utf8')
                    self.assertNotIn('</script>주행',h)
                    data=json.loads(h.split('id="record" type="application/json">')[1].split('</script>')[0])
                    self.assertTrue(data['frames'][0][4].startswith('data:image/jpeg'))
                    self.assertEqual(data['scans'][0][2],[0,1.5])
                    self.assertEqual(data['scans'][0][4],'laser')
                    self.assertTrue(data['report']['needs_review'])
                    self.assertEqual(len(data['events']),4)
                    case=out/'case.json';save(case,dict(data,event_s=.4,window_s=[0,.6]))
                    unpack(case,out/'unpack')
                    self.assertEqual(len(list((out/'unpack').glob('*.jpg'))),6)

    def test_scan_only_markers_and_rosout(self):
        from rosbags.rosbag2 import Writer
        from rosbags.typesys import get_typestore, Stores
        from field import suggest, selected
        import numpy as np
        store=get_typestore(Stores.ROS2_HUMBLE)
        types=store.types
        topics={'/laser':'sensor_msgs/msg/LaserScan','/rosout':'rcl_interfaces/msg/Log'}
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            cfg=suggest(topics)
            cfg['required']=['scan']
            self.assertEqual(set(selected(cfg,topics)),set(topics))
            save(root/'profile.json',cfg)
            (root/'marks.jsonl').write_text('{"wall_ns":100000000001,"text":"콘 진입","mission":"cones"}\n',encoding='utf8')
            (root/'system.csv').write_text('wall_ns,free_bytes,load1,available_ram_kib,max_thermal_zone_raw\n100000000002,1073741824,0.1,2097152,\n')
            with Writer(root/'bag',version=9) as w:
                conns={k:w.add_connection(k,v,typestore=store) for k,v in topics.items()}
                stamp=types['builtin_interfaces/msg/Time'](100,0)
                h=types['std_msgs/msg/Header'](stamp,'laser')
                scan=types[topics['/laser']](h,-1.,1.,1.,0.,0.1,0.1,8.,
                      np.array([1.,2.,3.],np.float32),np.array([],np.float32))
                w.write(conns['/laser'],100000000000,store.serialize_cdr(scan,topics['/laser']))
                for level in (20,30,40):
                    msg=types[topics['/rosout']](stamp,level,'driver','test','', '',0)
                    w.write(conns['/rosout'],100000000000+level*1000000,store.serialize_cdr(msg,topics['/rosout']))
            out=root/'review'
            pack(root,out)
            h=(out/'review.html').read_text(encoding='utf8')
            data=json.loads(h.split('id="record" type="application/json">')[1].split('</script>')[0])
            self.assertEqual([e[2] for e in data['events']][1:],['ROS WARN','ROS ERROR'])
            self.assertEqual(data['events'][0][3],'cones')
            self.assertEqual(data['system'][0][1:],[2.,1.,.1])
            self.assertEqual(data['frames'],[])
            self.assertGreater(data['scans'][0][2][0],0)
            self.assertTrue((out/'sectors.csv').read_text().splitlines()[1].endswith('3.0,2.0,1.0'))
