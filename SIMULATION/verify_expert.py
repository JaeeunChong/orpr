"""Closed-loop expert benchmark. All sensors and Gym physics stay enabled."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import json
import math
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor, as_completed
import multiprocessing as mp
import numpy as np
from simulator import RaceSim
from evaluation import clearance, outside

RESULTS=Path(os.environ.get('HY_RESULTS','expert_validation'))


def initialize(lock):
    global sim
    # Gym reads the generated map on construction. Serialize only that operation.
    with lock:
        sim=RaceSim()


def run(scenario,seed):
    s=sim
    s.reset(scenario,seed)
    if scenario==3 and seed==1:
        s.record(True)
    minimum=math.inf
    zone_speed=math.inf
    errors=[]
    was_out=False
    departures=0
    steer=90
    phases=set()
    original=s.contact
    def measured_contact():
        nonlocal minimum,was_out,departures,zone_speed
        hit=original()
        minimum=min(minimum,0. if hit else clearance(s))
        out=outside(s)
        departures+=int(out and not was_out)
        was_out=out
        if s.zone_start is not None and s.zone_time is None:
            zone_speed=min(zone_speed,float(s.obs['linear_vels_x'][0]))
        return hit
    s.contact=measured_contact
    try:
        for _ in range(4200):
            s.step(mode='demo')
            phases.add(s.expert.phase)
            assert 45<=s.steer_cmd<=135 and 90<=s.speed_cmd<=119
            assert abs(steer-s.steer_cmd)<=15
            steer=s.steer_cmd
            if s.mission!='WAIT_GREEN':
                errors.append(abs(s.expert.error))
            if s.finished or s.collision:
                break
        success=bool(s.finished and not s.collision and not departures and s.valid_route
                     and abs(s.obs['linear_vels_x'][0])<.0001 and s.bridge.command==(90,90)
                     and (scenario==1 or (s.zone_pass and s.mission=='RACE_FINISHED')))
        report=dict(scenario=scenario,seed=seed,success=success,mission=s.mission,
                    laps=s.lap_times,stop_s=s.t,ir_s=s.ir_total,zone_s=s.zone_time,
                    collisions=int(s.collision),departures=departures,min_clearance_m=minimum,
                    mean_error_m=float(np.mean(errors)),max_error_m=max(errors),
                    min_zone_speed=None if not math.isfinite(zone_speed) else zone_speed,
                    phases=sorted(phases),seq=s.seq,pose=s.pose(),speed=float(s.obs['linear_vels_x'][0]),
                    peak_curvature=float(max(abs(s.expert.k))),timeline=s.timeline)
        if s.log:
            s.log.flush()
            report['log']=str(s.log.path.relative_to(Path.cwd()))
            lines=[json.loads(row) for row in (s.log.path/'expert.jsonl').read_text().splitlines()]
            assert len(lines)==len(s.history) and all(r['local_waypoint'] is not None for r in lines)
            assert len(phases)==10,phases
            s.record(False)
        (RESULTS/f'case_{scenario}_{seed}.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        return scenario,seed,success,s.t,s.zone_time,minimum,departures
    finally:
        s.contact=original


if __name__=='__main__':
    RESULTS.mkdir(exist_ok=True)
    ctx=mp.get_context('spawn')
    cases=[(3,1),(1,1),(2,1)]+[(3,i) for i in range(2,12)]
    with ProcessPoolExecutor(max_workers=7,initializer=initialize,initargs=(ctx.Lock(),),mp_context=ctx) as pool:
        jobs=[pool.submit(run,*case) for case in cases]
        for job in as_completed(jobs):
            print(job.result(),flush=True)
