"""Audit a completed FULL RACE session. Pass the corresponding log directory."""
import collections
import json
import math
from pathlib import Path
import sys
from PIL import Image


def audit(root):
    def rows(name):
        with (root/(name+'.jsonl')).open(encoding='utf8') as stream:
            for line in stream:
                yield json.loads(line)
    expert=list(rows('expert'))
    commands=[r for r in rows('commands') if r['status'].startswith('demo |')]
    truth=[r for r in rows('ground_truth') if 'speed' in r]
    duration=truth[-1]['t']
    assert len(commands)==len(expert)==round(duration*30)
    assert all(abs(r['t']-i/30)<1e-8 for i,r in enumerate(expert))
    assert all(a['command']==b['command'] and a['t']==b['t'] for a,b in zip(commands,expert))
    assert all(r['valid'] and not r['collision'] and not r['outside'] and len(r['local_waypoint'])==2 for r in expert)
    phases=collections.Counter(r['phase'] for r in expert)
    assert len(phases)==10
    summary=dict(log=str(root),duration=duration,commands=len(expert),phases=phases)
    for sensor,hz in [('camera',20),('lidar',5.5)]:
        times={}
        for i,r in enumerate(rows(sensor)):
            assert r['seq']==i+1
            assert abs(r['t']-math.ceil(i/hz*90-1e-9)/90)<1e-8
            times[r['seq']]=r['t']
            if sensor=='camera':
                with Image.open(root/r['data']) as frame:
                    assert frame.size==(640,480) and frame.mode=='RGB'
                    frame.verify()
            else:
                assert len(r['data']['ranges'])==1455
        assert len(times)==1+math.floor(duration*hz+1e-9)
        assert all(times[r[sensor]]<=r['t']<times.get(r[sensor]+1,float('inf')) for r in expert)
        intervals=[times[i+1]-times[i] for i in range(1,len(times))]
        summary[sensor]=dict(count=len(times),observed_hz=(len(times)-1)/times[len(times)],
                             min_ms=1000*min(intervals),max_ms=1000*max(intervals))
    assert truth[-1]['mission']=='RACE_FINISHED' and truth[-1]['zone_pass']
    summary.update(zone=truth[-1]['zone_s'],stop_speed=truth[-1]['speed'])
    return summary


if __name__=='__main__':
    for arg in sys.argv[1:]:
        print(json.dumps(audit(Path(arg)),indent=2))
