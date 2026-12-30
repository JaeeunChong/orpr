"""Run 44 complete closed-loop races. Save metrics, not a training corpus."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor, as_completed
import json, math
from pathlib import Path
import numpy as np
from simulator import RaceSim
from evaluation import clearance, outside
from adapter import section

OUT=Path('fusion_results')
MODES=['Vehicle','Cone','Mixed','Random']


def initialize(lock):
    global sim
    with lock:
        sim=RaceSim()


def detected(s,o):
    """Check actual published returns against the near side of each top circle."""
    p=section(o,s.c['lidar']['height_m'])
    x,y,a=s.scan_pose
    dx,dy=p['x']-x,p['y']-y
    if not .3<math.hypot(dx,dy)<2.5:
        return False
    scan=s.scan
    k=round((math.atan2(dy,dx)-a+math.pi-scan.angle_min)%math.tau/scan.angle_increment)
    k%=len(scan.ranges)
    angle=a+scan.angle_min+k*scan.angle_increment-math.pi
    ex=x+scan.ranges[k]*math.cos(angle)
    ey=y+scan.ranges[k]*math.sin(angle)
    return abs(math.hypot(ex-p['x'],ey-p['y'])-p['radius'])<1e-6


def run(mode,seed):
    s=sim
    s.reset(3,seed,mode)
    assert len(s.objects)==21 and s.signs[-1]['panel_x']==s.track.stop_x
    assert len(s.obstacles)==2
    minimum=passing=math.inf
    departures=0
    prev=False
    errors=[]
    orig=s.contact
    seen=set()
    camera=set()
    scan=frame=-1
    lanes=set()
    restored=False
    def measure():
        nonlocal minimum,passing,departures,prev
        hit=orig()
        out=outside(s)
        departures+=int(out and not prev)
        prev=out
        minimum=min(minimum,0. if hit else clearance(s))
        if s.lap==2:
            passing=min(passing,clearance(s,s.obstacles))
        return hit
    s.contact=measure
    try:
        for _ in range(4100):
            s.step(mode='demo')
            if s.mission!='WAIT_GREEN':
                errors.append(abs(s.expert.error))
            x,y,_=s.pose()
            if s.lap==2 and y<1.2:
                if s.track.start<x<s.track.end:
                    lanes.add(int(y<s.track.b))
                if x>s.track.end and y>s.track.b:
                    restored=True
                if s.seq['lidar']!=scan:
                    scan=s.seq['lidar']
                    for o in s.obstacles:
                        if detected(s,o):
                            seen.add(o['slot'])
                if s.seq['camera']!=frame:
                    frame=s.seq['camera']
                    for o in s.obstacles:
                        if .7<o['x']-x<1.4 and o['slot'] not in camera:
                            if np.any(np.all(s.image==o['color'][::-1],axis=2)):
                                camera.add(o['slot'])
            if s.finished or s.collision:
                break
        names=[e['event'] for e in s.timeline]
        order=['red_cone_spawned','obstacle_vehicles_spawned','lap1_stop','signal_green',
               'lap2_start','cone_entry','track_return','obstacle_entry','obstacle_exit','ir40','ir80','checker_finish','finish']
        ordered=all(names.count(k)==1 for k in order) and [names.index(k) for k in order]==sorted(names.index(k) for k in order)
        success=bool(ordered and s.finished and s.valid_route and s.zone_pass and len(lanes)==2 and restored
                     and not s.collision and not departures and s.bridge.command==(90,90)
                     and abs(s.obs['linear_vels_x'][0])<.0001 and s.mission=='RACE_FINISHED')
        row=dict(mode=mode,layout=s.layout,seed=seed,success=success,laps=s.lap_times,ir=s.ir_total,
                 t=s.t,zone=s.zone_time,collisions=int(s.collision),departures=departures,
                 min_m=minimum,passing_m=passing if math.isfinite(passing) else None,
                 mean_m=float(np.mean(errors)),max_m=max(errors),lidar=sorted(seen),camera=sorted(camera),
                 lanes=sorted(lanes),restored=restored,stop_speed=float(s.obs['linear_vels_x'][0]),
                 obstacles=s.obstacles,events=s.timeline)
        (OUT/f'{mode}_{seed}.json').write_text(json.dumps(row,allow_nan=False,indent=2))
        return mode,seed,s.layout,success,round(minimum,4),round(passing,4),len(seen),len(camera)
    finally:
        s.contact=orig


if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    ctx=mp.get_context('spawn')
    with ProcessPoolExecutor(max_workers=7,initializer=initialize,initargs=(ctx.Lock(),),mp_context=ctx) as pool:
        jobs=[pool.submit(run,m,i) for i in range(1,12) for m in MODES]
        for j in as_completed(jobs):
            print(j.result(),flush=True)
