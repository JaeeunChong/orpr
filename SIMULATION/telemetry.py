"""Per-run logs. Evaluation is never included in sensor messages."""
from datetime import datetime
from pathlib import Path
import json
from queue import Queue
from threading import Thread
from time import perf_counter
from adapter import scan_json
from evaluation import clearance


class Recorder:
    def __init__(self, root, cfg, asynchronous=False):
        self.path = Path(root)/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.path.mkdir(parents=True)
        (self.path/'config.json').write_text(json.dumps(cfg,indent=2))
        self.last = {}
        self.pending = None

        self.write_ms=0.
        self.error=None
        self.files={}
        self.jobs=Queue(maxsize=128) if asynchronous else None
        self.worker=None
        if self.jobs is not None:
            self.worker=Thread(target=self._run,name='telemetry-writer',daemon=True)
            self.worker.start()

    def _run(self):
        while True:
            job=self.jobs.get()
            try:
                if job is None:
                    return
                if self.error is None:
                    self._write(*job)
            except Exception as exc:
                self.error=exc
            finally:
                self.jobs.task_done()

    def _check(self):
        if self.error is not None:
            raise RuntimeError('Telemetry writer failed') from self.error

    def _write(self,stream,row,frame):
        start=perf_counter()
        if frame is not None:
            frame.save(self.path/row['data'],compress_level=1)
        if stream=='lidar':
            row['data']=scan_json(row['data'])
        line=json.dumps(row,allow_nan=False)+'\n'
        if self.jobs is None:
            with (self.path/(stream+'.jsonl')).open('a',encoding='utf8') as f:
                f.write(line)
        else:
            if stream not in self.files:
                self.files[stream]=(self.path/(stream+'.jsonl')).open('a',encoding='utf8')
            self.files[stream].write(line)
        self.write_ms+=(perf_counter()-start)*1000

    def append(self,stream,frame=None,**row):
        if self.jobs is None:
            self._write(stream,row,frame)
        else:
            self._check()
            # Backpressure, never discard a training sample.
            self.jobs.put((stream,row,frame))

    def flush(self):
        if self.jobs is not None:
            self.jobs.join()
            for f in self.files.values():
                f.flush()
            self._check()

    def close(self):
        if self.worker is not None:
            self.jobs.put(None)
            self.worker.join()
            self.worker=None
            for f in self.files.values():
                f.close()
            self.files.clear()
        self._check()

    def sensor(self,name,seq,stamp,received,payload):
        previous = self.last.get(name)
        self.last[name] = received
        if name=='camera':
            value = f'frame_{seq:06}.png'

        else:
            value = payload
        self.append(name,frame=payload if name=='camera' else None,seq=seq,t=stamp,received=received,delay=received-stamp,
                    period=None if previous is None else received-previous,data=value)

    def control(self,s):
        if s.mode=='demo' and not s.collision and s.mission!='RACE_FAILED':
            self.pending=dict(t=s.t,phase=s.expert.phase,mission=s.mission,lap=s.lap,
                              camera=s.seq['camera'],lidar=s.seq['lidar'],command=s.bridge.command,
                              sync=s.sync(),local_waypoint=s.expert.local,target_speed=s.expert.speed,
                              lateral_error=s.expert.error)
        self.append('commands',t=s.t,command=s.bridge.command,status=s.bridge.status,
                    camera=s.seq['camera'],lidar=s.seq['lidar'],compute_ms=s.compute_ms)

    def evaluate(self,s):
        if self.pending is not None:
            self.append('expert',**self.pending,collision=bool(s.collision),outside=bool(s.outside),
                        valid=not (s.collision or s.outside))
            self.pending=None
        active=s.flags['obstacle_vehicles_spawned'] and s.obstacles
        gap=clearance(s,s.obstacles) if active else None
        if gap is not None:
            s.min_gap=gap if s.min_gap is None else min(s.min_gap,gap)
        self.append('ground_truth',t=s.t,passing_clearance=gap,minimum_passing_clearance=s.min_gap,
                    seed=s.seed,layout=s.layout,passing_active=bool(active),sync=s.sync(),rear=s.rear(),center=s.pose(),lap=s.lap,
                    speed=float(s.obs['linear_vels_x'][0]),collision=bool(s.collision),
                    outside=bool(s.outside),zone_s=s.zone_time,zone_pass=s.zone_pass,
                    lap_times=s.lap_times.copy(),mission=s.mission,reason=s.reason)
