"""Monotonic scheduling for the existing fixed-step simulation."""
from collections import deque
from threading import Condition, Thread, Event
from time import perf_counter


class Runner:
    def __init__(self,sim,rate='realtime'):
        self.sim=sim
        self.condition=Condition(sim.lock)
        self.pending=Event()
        self.done=Event()
        self.closed=False
        self.period=1/sim.c['vehicle']['command_hz']
        self.rate=rate
        self.clear()
        self.worker=Thread(target=self._run,name='fixed-step',daemon=True)
        self.worker.start()

    def clear(self):
        self.running=False
        self.control='paused'
        self.command=(90,90)
        self.manual_at=0.
        self.wall=0.
        self.samples=deque()
        self.waited=0.
        self.error=None
        self.done.clear()

    def _elapsed(self,now):
        return self.wall+(now-self.started if self.running else 0.)

    def _anchor(self):
        now=perf_counter()
        self.wall=self._elapsed(now)
        self.started=now
        self.anchor_sim=self.sim.t
        self.samples.clear()
        self.samples.append((now,self.sim.t))

    def configure(self,rate):
        if rate not in ('realtime','fast'):
            raise ValueError('Unknown clock mode')
        if self.rate!=rate:
            self._anchor()
            self.rate=rate
            self.condition.notify_all()

    def start(self,mode,steering=90,speed=90):
        if mode not in ('manual','demo','algorithm'):
            raise ValueError('Unknown drive mode')
        if self.sim.finished or self.sim.collision or self.error:
            return
        self.command=(steering,speed)
        self.manual_at=perf_counter()
        self.control=mode
        if not self.running:
            self._anchor()
            self.running=True
            self.done.clear()
        self.condition.notify_all()

    def pause(self,reason='paused'):
        if self.running:
            self.wall=self._elapsed(perf_counter())
        self.running=False
        self.control='paused'
        self.sim.stop(reason)
        if self.sim.log:
            self.sim.log.flush()
        self.done.set()
        self.condition.notify_all()

    def metrics(self):
        now=perf_counter()
        wall=self._elapsed(now)
        if len(self.samples)>1:
            a,b=self.samples[0],self.samples[-1]
            current=(b[1]-a[1])/max(b[0]-a[0],1e-9)
        else:
            current=0.
        return dict(wall=wall,rtf=current,average_rtf=self.sim.t/wall if wall else 0.,
                    rate=self.rate,running=self.running,wait_s=self.waited,
                    runtime_error=self.error,frames=self.sim.seq.copy())

    def _run(self):
        with self.condition:
            while not self.closed:
                if not self.running:
                    self.condition.wait()
                    continue
                if self.pending.is_set():
                    self.condition.wait(.001)
                    continue
                now=perf_counter()
                if self.control=='manual' and now-self.manual_at>self.sim.c['timeouts']['motor']:
                    self.pause('manual_timeout')
                    continue
                if self.rate=='realtime':
                    due=self.started+(self.sim.t-self.anchor_sim)+self.period
                    if due>now:
                        self.condition.wait(due-now)
                        self.waited+=perf_counter()-now
                        continue
                try:
                    self.sim.step(*self.command,mode=self.control)
                    now=perf_counter()
                    self.samples.append((now,self.sim.t))
                    while len(self.samples)>2 and self.samples[1][0]<now-2:
                        self.samples.popleft()
                    if self.sim.finished or self.sim.collision:
                        self.wall=self._elapsed(now)
                        self.running=False
                        self.control='paused'
                        self.done.set()
                except Exception as exc:
                    self.error=repr(exc)
                    self.wall=self._elapsed(perf_counter())
                    self.running=False
                    self.control='paused'
                    self.done.set()

    def acquire(self):
        # A fast loop may otherwise immediately reacquire its lock on every tick.
        self.pending.set()
        self.condition.acquire()
        self.pending.clear()

    def release(self):
        self.condition.notify_all()
        self.condition.release()

    def close(self):
        self.acquire()
        try:
            self.closed=True
            self.running=False
            self.sim.stop('shutdown')
            self.sim.record(False)
        finally:
            self.release()
            self.worker.join()
