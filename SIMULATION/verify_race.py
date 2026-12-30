"""Integration checks for the continuous race. No ROS or web server required."""
from pathlib import Path
import math
import json
from unittest.mock import patch
import numpy as np
from simulator import RaceSim
from adapter import scan_at


def check_objects(s,before,after):
    # Observer poses are independent probes, not changes to the live car.
    for obj in after[len(before):]:
        pose = (obj['x']+.85,obj['y'],math.pi)
        images = [s.camera.render(pose,group,'red').tobytes() for group in (before,after)]
        assert images[0]!=images[1]
        scans = [scan_at(pose,group,s.c['lidar'],0).ranges for group in (before,after)]
        assert (scans[0]!=scans[1])==(obj['height']>=s.c['lidar']['height_m'])
        with patch.object(s,'pose',return_value=(obj['x'],obj['y'],0.)):
            with patch.object(s,'objects',before):
                assert not s.contact()
            assert s.contact()


def run(auto):
    s=RaceSim()
    s.reset(3)
    assert s.mission=='READY' and s.signal=='green' and len(s.objects)==21
    assert s.bridge.command==(90,90) and not s.timeline and not any(s.flags.values())
    assert not any(o['kind']=='car' for o in s.objects)
    s.auto_green=auto
    if auto:
        s.record(True)
    counts=[21]
    for i in range(1100):
        before=s.objects[:]
        s.step(mode='demo')
        assert not s.outside and not s.collision
        if len(s.objects)!=len(before):
            counts.append(len(s.objects))
            assert s.signal=='red'
            check_objects(s,before,s.objects)
            row=s.timeline[-1]
            if len(before)==21:
                assert row['rear_edge'][1]<s.track.h-s.track.r
                assert not any(o['kind']=='car' for o in s.objects)
            else:
                assert row['rear_edge'][0]>s.track.end
            assert all(abs(s.received[k]-row['t'])<=1/s.c[k]['hz']+.012 for k in s.received)
        if s.mission=='WAIT_GREEN':
            break
    assert counts==[21,22,24] and s.in_box() and s.flags['lap1_completed']
    assert s.bridge.command==(90,90) and abs(s.obs['linear_vels_x'][0])<.0001
    assert s.lap_count==1 and s.lap==1 and not s.finished
    pose=s.pose()
    history=s.history[:]
    ids=[id(o) for o in s.objects]
    recorder=s.log
    stamp=s.t
    seq=s.seq.copy()
    for _ in range(90 if auto else 120):
        s.step(mode='demo')
        assert not s.collision and math.dist(s.pose(),pose)<.00001
    if not auto:
        assert s.lap==1 and s.mission=='WAIT_GREEN'
        s.set_signal('green')
    assert s.lap==2 and s.signal=='green' and s.mission=='LAP2_RUNNING'
    assert s.mode=='demo' and s.bridge.command==(90,90)
    assert s.history[:len(history)]==history and [id(o) for o in s.objects]==ids
    assert s.t>=stamp+2.99 and s.log is recorder and all(s.seq[k]>seq[k] for k in seq)
    s.step(mode='manual',speed=99)
    assert s.obs['linear_vels_x'][0]>0 and s.pose()[0]<pose[0]
    s.event('manual_probe','LAP 2 motion test')
    for name in ['red_cone_spawned','obstacle_vehicles_spawned','lap1_stop','lap2_start']:
        assert sum(r['event']==name for r in s.timeline)==1
    if auto:
        s.log.flush()
        rows=[json.loads(l) for l in (s.log.path/'events.jsonl').read_text().splitlines()]
        assert len(rows)==len(s.timeline)
        assert {json.loads(l)['phase'] for l in (s.log.path/'expert.jsonl').read_text().splitlines()}=={'lane_following','signal_stop'}
        print('log',s.log.path)
        Path('race_events.json').write_text(json.dumps(rows,indent=2))
    print('PASS',auto,s.lap_times,s.t,pose,counts)
    s.reset(3,17)
    assert s.full[0]['x']==s.full[21]['x']
    s.reset(3)
    assert not s.timeline and not any(s.flags.values()) and not s.history and not s.lap_times
    assert s.seq=={'camera':1,'lidar':1} and len(s.objects)==21 and s.t==0 and s.signal=='green'
    # Inject repeated and reverse gate crossings only in the evaluation layer.
    s.crossed_start=True
    for _ in range(2):
        for a,b in [((.18,3.1,-math.pi/2),(.18,2.7,-math.pi/2)),
                    ((6,.55,0),(6.5,.55,0))]:
            for src,dst in [(b,a),(a,b)]:
                with patch.object(s,'pose',return_value=dst):
                    s.spawn(src)
    assert len(s.objects)==24 and len(s.timeline)==5
    print('PASS reset and reverse/repeated gate probes')


def check_gate_sequence():
    # Scripted evaluation inputs only. This is not a driven LAP 2.
    s=RaceSim()
    s.reset(2)
    s.begin()
    s.t=.5
    s.gates((2.6,4.),(2.58,4.))
    assert s.crossed_start and not s.finished
    for x,y in [(1.6,3.6),(1.45,2.5),(.2,1.9),(1.2,.55),(2.,.54),(4.,.17),(6.5,.55)]:
        with patch.object(s,'pose',return_value=(x,y,0.)):
            s.lap2_progress(x,y)
    assert s.mission=='LAP2_OBSTACLES_CLEARED'
    s.t=12
    s.gates((7.,2.26),(7.,s.track.zone_start_y))
    s.t=32
    s.gates((3.25,4.),(s.track.stop_x,4.))
    s.t=33
    s.gates((2.6,4.),(s.track.finish_x,4.))
    assert s.valid_route and s.finished and s.zone_pass and s.lap_times[2]==33
    print('PASS scripted gate sequence')


if __name__=='__main__':
    check_gate_sequence()
    run(True)
    run(False)
