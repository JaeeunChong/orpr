"""Run .venv\Scripts\python.exe verify_sim.py [--demo] [--orda PATH]."""
import argparse
import ast
import base64
import json
import math
import tempfile
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image
from simulator import RaceSim
from adapter import scan_at, slice_radius, section
from unittest.mock import patch
from algorithm import scan_points
from telemetry import Recorder


def verify_lidar(s):
    cfg = dict(s.c['lidar'],rear_axle_x=0,beams=1440)
    cone = dict(s.objects[0],x=1.,y=0.)
    r = slice_radius(cone,.274)
    assert abs(2*r-.048)<.0001
    def scan(*obs):
        return scan_at((0,0,0),obs,cfg,0)
    assert all(np.isinf(scan().ranges))
    for idx,x,y in [(720,1,0),(1080,0,1),(0,-1,0),(360,0,-1)]:
        msg = scan(dict(cone,x=x,y=y))
        assert abs(msg.ranges[idx]-(1-r))<1e-8
        X,Y = scan_points(msg)
        assert np.allclose([X.mean(),Y.mean()],[x,y],atol=.03)
    for obj in (dict(cone,height=.273),dict(cone,x=12.1),dict(cone,x=.1),*s.signs,dict(s.objects[-1],height=.270)):
        assert all(np.isinf(scan(obj).ranges)),obj
    assert math.isfinite(scan(dict(s.objects[-1],height=.28,x=1,y=0)).ranges[720])
    assert math.isfinite(scan(dict(cone,x=11.99)).ranges[720])
    assert math.isfinite(scan(dict(cone,x=.18)).ranges[720])
    print('PASS ranges, 4 directions, empty world, height filtering, cone diameter',2*r)


def orda_check(path,s):
    # Compare against the supplied scan_points method without importing ROS modules.
    with zipfile.ZipFile(path) as z:
        src = z.read('hanyang_finals/hanyang_finals/driving.py').decode()
        tree = ast.parse(src)
        fn = next(f for f in ast.walk(tree) if isinstance(f,ast.FunctionDef) and f.name=='scan_points')
        assert 'angles - math.radians' in ast.unparse(fn)
        assert 'Int16MultiArray' in src and "desired_encoding='bgr8'" in src
        assert '0.25' in z.read('hanyang_finals/hanyang_finals/motor.py').decode()
        assert '0.40' in src and '0.50' in src
    data = s.sensors()
    assert set(data)=={'/scan','/camera/image_raw','/motor','/hanyang_finals/status'}
    image = data['/camera/image_raw']
    bgr = np.frombuffer(base64.b64decode(image['data']),np.uint8).reshape(480,640,3)
    assert np.array_equal(bgr,s.get_camera_rgb()[:,:,::-1])
    scan = SimpleNamespace(**data['/scan'])
    distances = np.asarray(scan.ranges,float)
    bearings = scan.angle_min+np.arange(len(distances))*scan.angle_increment-math.pi
    valid = np.isfinite(distances)&(distances>=scan.range_min)&(distances<=scan.range_max)
    assert np.allclose(scan_points(s.scan),[distances[valid]*np.cos(bearings[valid]),distances[valid]*np.sin(bearings[valid])])
    print('PASS orda topic payloads, raw scan conversion and BGR')


def verify(s,args):
    s.reset(2)
    assert len(s.objects)==24 and len(s.signs)==2
    car=s.obstacles[0]
    assert section(car,.286) is None
    assert section(car,.274)['radius']==.035
    assert section(car,.235)['length']==.095
    assert section(car,.2)['length']==.16
    assert section(car,.1)['length']==.44
    for dx,hit in [(-.43,True),(-.45,False)]:
        with patch.object(s,'pose',return_value=(car['x']+dx,car['y'],0.)):
            assert bool(s.contact())==hit
    assert any(o['panel_x']==s.track.stop_x and o['panel_y']>4.18 for o in s.signs)
    print('PASS vehicle slices, physical rear overlap and IR alignment')
    assert all(o['color']==s.c['mission']['green_cone_color'] for o in s.objects[:21])
    assert s.objects[21]['color']==s.c['mission']['red_cone_color']
    assert s.objects[21]['x']==s.objects[0]['x']
    assert abs(s.objects[21]['y']-s.track.start_y)<1e-9
    assert not s.contact()
    original = s.objects
    s.reset(2,7)
    assert s.objects!=original and s.objects[21]['x']==s.objects[0]['x']
    s.reset(2)
    assert s.objects==original and s.bridge.command==(90,90)
    assert s.image.shape==(480,640,3) and s.image.dtype==np.uint8
    assert len(s.scan.ranges)==1455 and abs(min(s.scan.ranges[726:729])-1.431)<.003
    verify_lidar(s)
    if args.orda:
        orda_check(args.orda,s)
    for color,rgb in [('red',(235,40,32)),('yellow',(230,180,24)),('green',(35,235,80))]:
        frame = s.camera.render((3.95,4.,math.pi),[],color)
        assert np.any(np.all(np.asarray(frame)==rgb,axis=2)),color
    for sign in s.signs:
        pose = (6.99,1.3,math.pi/2) if sign['label']=='40' else (5.,4.,math.pi)
        assert np.any(np.all(np.asarray(s.camera.render(pose,[],'red',[sign]))==(225,36,35),axis=2))
    print('PASS mission reset, randomization, camera, lights, signs')
    s.step(mode='algorithm')
    assert s.bridge.command==(90,90) and s.bridge.state=='todo'
    s.fn = lambda image,scan:(45,99,'left')
    s.step(mode='algorithm')
    assert s.bridge.command==(75,99)
    s.step(135,90)
    assert s.bridge.command==(90,90)
    s.reset()
    for name,timeout in [('camera',.4),('lidar',.5)]:
        s.enabled[name]=False
        s.fn=lambda image,scan:(90,90,'live')
        while s.t-s.received[name]<=timeout:
            s.step(mode='algorithm')
        s.step(mode='algorithm')
        assert s.bridge.state=='waiting_'+name and s.bridge.command==(90,90)
        s.enabled[name]=True
        s.step()
    s.step(45,99)
    for _ in range(8):
        s.step(mode='drop_motor')
    assert s.bridge.state=='motor_timeout' and s.bridge.command==(90,90)
    s.stop('shutdown')
    assert s.bridge.command==(90,90)
    print('PASS neutral, steering slew and three watchdogs')
    s.reset(2)
    with tempfile.TemporaryDirectory(dir='.') as tmp:
        s.log=Recorder(tmp,s.c)
        for _ in range(60):
            s.step(mode='algorithm')
        assert s.seq==dict(camera=41,lidar=12),s.seq
        def rows(key):
            return [json.loads(line) for line in (s.log.path/(key+'.jsonl')).read_text().splitlines()]
        assert len(rows('commands'))==60 and len(rows('ground_truth'))==60
        assert len(rows('camera'))==40 and len(rows('lidar'))==11
        assert Image.open(s.log.path/rows('camera')[0]['data']).size==(640,480)
        assert 'rear' not in rows('commands')[0]
        for duration in (19.9,20.,20.1):
            s.zone_start=s.zone_time=None
            s.t=3.
            s.gates((7.,2.),(7.,s.track.zone_start_y))
            s.t+=duration
            s.gates((3.4,4.),(s.track.stop_x,4.))
            assert s.zone_pass==(duration>=20)
        s.record(False)
    print('PASS 2 seconds, 60 commands, 40 frames, 11 scans plus initial snapshots, IR 19.9/20/20.1')
    if args.demo:
        s.reset()
        for i in range(1250):
            s.step(mode='demo')
            assert not s.collision and not s.outside
            if s.lap_count:
                break
        assert s.lap_count==1 and len(s.objects)==24
        assert s.finished and s.mission=='WAIT_GREEN' and s.in_box()
        saved=s.pose(),s.t,len(s.timeline)
        for _ in range(300):
            s.step(mode='demo')
        assert saved==(s.pose(),s.t,len(s.timeline)) and not s.collision
        print('PASS demo and 300 post-finish commands',i+1,s.t,s.lap_times)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--orda',type=Path)
    parser.add_argument('--demo',action='store_true')
    verify(RaceSim(),parser.parse_args())
