import base64, io, math, threading, json, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np
import pyglet
pyglet.options['shadow_window']=False
import gym
import f110_gym
from f110_gym.envs.collision_models import get_vertices, collision
from track import Track, load_config, ROOT
from camera import Camera, bgr_image
from adapter import section, Bridge, scan_at, scan_json, translate, header
from telemetry import Recorder
import algorithm


from race import Race
from expert import Expert
from evaluation import corridor, outside

class RaceSim(Race):
    def __init__(self):
        self.c = load_config()
        self.track = Track(self.c)
        self.lock = threading.RLock()
        self.log = None
        self.fn = algorithm.compute_command
        v = self.c['vehicle']
        self.center = v['length']/2-v['rear_overhang']
        self.lr = v['wheelbase']*v['gym_lr_ratio']
        p,texture = self.track.generate()
        self.camera = Camera(self.c['camera'],self.track,texture)
        self.env = gym.make('f110_gym:f110-v0',map=str(p),map_ext='.png',num_agents=1,timestep=1/90)
        params = dict(self.env.params)
        params.update(length=v['length'],width=v['width'],lf=v['wheelbase']-self.lr,lr=self.lr,
                      s_min=-math.radians(v['max_steer_deg']),s_max=math.radians(v['max_steer_deg']),
                      v_min=-0.5,v_max=v['max_speed'],a_max=v['acceleration'])
        params.update(v['gym_overrides'])
        self.env.update_params(params)
        self.reset()

    def reset(self,lap=1,seed=1,obstacles=None):
        if hasattr(self,'bridge'):
            self.stop('reset')
            self.record(False)
        self.log = None
        self.scenario,self.seed = int(lap),int(seed)
        self.lap = 2 if self.scenario==2 else 1
        self.events = self.c['events']
        self.signal = self.events[f'lap{self.lap}_signal']
        self.signs = self.track.signs()
        self.light = self.track.light()
        self.obstacle_mode=(obstacles or self.c['passing_obstacles']['mode']).capitalize()
        self.layout=self.track.layout(self.obstacle_mode,self.seed)
        self.full = self.track.objects(2,self.seed,self.layout)
        self.obstacles=[o for o in self.full if o.get('role')=='passing']
        for o in self.full:
            o['section']=section(o,self.c['lidar']['height_m'])
        self.min_gap=None
        self.objects = self.full[:] if self.lap==2 else self.full[:self.c['mission']['green_cone_count']]
        self.path = self.track.path
        self.last_index = self.progress = self.lap_count = self.tick = 0
        self.t = self.compute_ms = 0.
        self.outside = self.collision = self.finished = False
        self.zone_start = self.zone_time = self.zone_pass = None
        self.lap_start = self.stop_since = None
        self.lap_times = {}
        self.history = []
        self.departures = 0
        self.mode = 'paused'
        self.reset_race()
        self.expert = Expert(self)
        self.corridor = corridor(self)
        self.bridge = Bridge(self.c)
        self.steer_cmd = self.speed_cmd = 90
        agent = self.env.unwrapped.sim.agents[0]
        agent.steer_buffer_size = self.c['vehicle']['steering_delay_ticks_90hz']
        agent.steer_buffer = np.empty(0)
        start = translate(self.track.start_pose,self.lr-self.center)
        self.obs,*_ = self.env.reset(np.array([start]))
        self.preview_key=None
        self.seq = dict(camera=0,lidar=0)
        self.deadline = dict(camera=0,lidar=0)
        self.received = {}
        self.enabled = dict(camera=True,lidar=True)
        self.sample()

    def rear(self):
        gym_pose = tuple(float(self.obs[k][0]) for k in ('poses_x','poses_y','poses_theta'))
        return translate(gym_pose,-self.lr)

    def pose(self):
        return translate(self.rear(),self.center)

    def sample(self):
        for name in self.seq:
            cfg = self.c[name]
            if not self.enabled[name] or self.t+1e-10 < self.deadline[name]:
                continue
            # Publish the first physics snapshot on/after each deadline. No stale bursts.
            self.seq[name] += 1
            self.deadline[name] = (math.floor(self.t*cfg['hz']+1e-9)+1)/cfg['hz']
            self.received[name] = self.t
            if name=='camera':
                self.frame = self.camera.render(self.rear(),self.objects,self.signal,self.signs)
                self.frame_signal = self.signal
                self.image = bgr_image(np.asarray(self.frame))
                payload = self.frame
            else:
                self.scan_pose = translate(self.rear(),cfg['rear_axle_x'],cfg['left_m'])
                self.scan = scan_at(self.rear(),self.objects+self.signs+[self.light],cfg,self.t)
                payload = self.scan
            if self.log:
                self.log.sensor(name,self.seq[name],self.t,self.t,payload)

        self.refresh = False

    def get_camera_rgb(self):
        return np.asarray(self.frame)

    def get_lidar_scan(self):
        return np.array(self.scan.ranges)

    def record(self,on):
        if bool(self.log)==bool(on):
            return
        if on:
            self.log = Recorder(ROOT/'logs',self.c,asynchronous=True)
            self.log.append('ground_truth',t=self.t,lap=self.lap,seed=self.seed,obstacle_mode=self.obstacle_mode,layout=self.layout,passing_plan=self.obstacles,objects=self.objects[:])
            for row in self.timeline:
                self.log.append('events',**row)
            for name,data in [('camera',self.frame),('lidar',self.scan)]:
                t = self.received[name]
                self.log.sensor(name,self.seq[name],t,t,data)
            self.log.control(self)
            self.log.evaluate(self)
        else:
            self.log.close()
            self.log = None

    def stop(self,reason='paused'):
        self.mode = 'paused'
        self.steer_cmd,self.speed_cmd = self.bridge.stop(reason)
        if self.log:
            self.log.control(self)

    def contact(self):
        v = self.c['vehicle']
        x,y,a = self.pose()
        vehicle = get_vertices(np.array([x,y,a]),v['length'],v['width'])
        for o in self.objects+[self.light]+self.signs:
            if o['kind']=='sign':
                px,py = o['panel_x'],o['panel_y']
            else:
                px,py = o['x'],o['y']
            side = o.get('base',o.get('diameter',o.get('width')))
            length = o.get('length',side)
            if math.hypot(px-x,py-y) > .5*(math.hypot(length,side)+math.hypot(v['length'],v['width'])):
                continue
            if collision(vehicle,get_vertices(np.array([px,py,0.]),length,side)):
                return True
        return False

    def demo(self):
        if self.lap==2:
            return self.expert.command(self)
        x,y,a = self.pose()
        target = self.path[(self.last_index+12)%len(self.path)]
        self.expert.waypoint(self,target,self.path[self.last_index],self.path[(self.last_index+1)%len(self.path)]-self.path[self.last_index-1])
        self.expert.phase = 'lane_following'
        delta = math.atan2(target[1]-y,target[0]-x)-a
        v = self.c['vehicle']
        steer = math.atan2(2*v['wheelbase']*math.sin(delta),max(.1,math.dist(target,[x,y])))
        speed = .68 if abs(steer)<.22 else .45
        if self.mission in ('WAIT_GREEN','RACE_FAILED'):
            self.expert.speed = 0.
            self.expert.phase = 'signal_stop'
            return 90,90
        if self.mission=='LAP1_FINISH_APPROACH':
            self.expert.phase = 'signal_stop'
            lo,hi,_,_ = self.box()
            remaining = x-(lo+hi)/2
            braking = .55*v['acceleration']
            if remaining<=.010:
                self.expert.speed = 0.
                return 90,90
            speed = min(speed,math.sqrt(2*braking*remaining))
        self.expert.speed = speed
        return 90-45*np.clip(steer/math.radians(v['max_steer_deg']),-1,1),90+29*speed/v['max_speed']

    def step(self,steering=90,speed=90,mode='manual'):
        if self.finished or self.collision:
            return
        if mode=='paused':
            self.stop()
            return
        if self.mission=='READY':
            if self.lap==2 and mode=='demo':
                self.set_signal('green')
            self.begin()
        self.mode = mode
        v = self.c['vehicle']
        self.compute_ms = 0.
        if mode=='algorithm':
            start = time.perf_counter()
            self.bridge.control(self.t,self.image,self.scan,self.received,self.fn)
            self.compute_ms = (time.perf_counter()-start)*1000
            if self.compute_ms>1000*self.c['timeouts']['motor']:
                self.bridge.stop('motor_timeout')
        elif mode=='demo':
            self.bridge.send(self.t,*self.demo(),'demo')
        elif mode=='manual':
            self.bridge.send(self.t,steering,speed,'manual')
        elif mode!='drop_motor':
            raise ValueError('unknown mode')
        self.steer_cmd,self.speed_cmd = self.bridge.read(self.t)
        if self.log:
            self.log.control(self)
        delta = math.radians(v['max_steer_deg'])*(90-self.steer_cmd)/45
        vel = v['max_speed']*(self.speed_cmd-90)/29
        for _ in range(90//v['command_hz']):
            old_pose = self.pose()
            old = translate(self.rear(),self.events['ir_from_rear'])
            target = vel
            if v['braking_limit'] is not None:
                target = max(target,float(self.obs['linear_vels_x'][0])-v['braking_limit']/90)
            self.obs,*_ = self.env.step(np.array([[delta,target]]))
            self.tick += 1
            self.t = self.tick/90
            self.spawn(old_pose)
            self.gates(old,translate(self.rear(),self.events['ir_from_rear']))
            self.collision = self.contact()
            self.sample()
            if self.collision:
                self.event('collision','physical contact','RACE_FAILED')
                self.stop('collision')
                break
            if self.finished:
                break
        self.update_mission()
        if self.refresh:
            self.sample()
        x,y,_ = self.pose()
        was_outside=self.outside
        self.outside = outside(self)
        if self.outside and not was_outside:
            self.departures += 1
        if self.lap==1 and self.outside:
            self.valid_route = False
        self.history.append([x,y])

        if self.log:
            self.log.evaluate(self)
            if self.finished or self.collision:
                self.log.flush()

    def sync(self):
        return dict(camera_seq=self.seq['camera'],scan_seq=self.seq['lidar'],
                    camera_t=self.received['camera'],scan_t=self.received['lidar'],
                    dt=self.received['camera']-self.received['lidar'])

    def sensors(self):
        from dataclasses import asdict
        image = dict(header=asdict(header('camera_optical_frame',self.received['camera'])),
                     height=self.image.shape[0],width=self.image.shape[1],encoding='bgr8',
                     step=self.image.strides[0],is_bigendian=0,
                     data=base64.b64encode(self.image.tobytes()).decode())
        return {'/camera/image_raw':image,'/scan':scan_json(self.scan),
                '/motor':dict(data=list(self.bridge.command)),
                '/hanyang_finals/status':dict(data=self.bridge.status)}

    def preview(self):
        key=(id(self.camera),self.seq['camera'],self.signal,self.t if self.refresh else None)
        if getattr(self,'preview_key',None)!=key:
            b=io.BytesIO()
            image=self.frame
            if self.mode=='paused' and self.frame_signal!=self.signal:
                # A UI-only preview must not publish a duplicate sensor sample.
                image=self.camera.render(self.rear(),self.objects,self.signal,self.signs)
            image.save(b,format='JPEG',quality=80)
            self.preview_image='data:image/jpeg;base64,'+base64.b64encode(b.getvalue()).decode()
            self.preview_key=key
        return self.preview_image

    def state(self,include_camera=True,include_paths=True):
        o=self.obs;x,y,a=self.pose();result=dict(pose=[x,y,a],speed=float(o['linear_vels_x'][0]),scan=[r if math.isfinite(r) else None for r in self.scan.ranges],scan_pose=self.scan_pose,scan_start=self.scan.angle_min-math.radians(self.c['lidar']['front_deg']),scan_step=self.scan.angle_increment,light=self.light,status_text=self.bridge.status,recording=bool(self.log),mission=self.mission,zone_pass=self.zone_pass,lap_times=self.lap_times,elapsed=self.t,steering=self.steer_cmd,speed_command=self.speed_cmd,collision=self.collision,outside=self.outside,lap=self.lap,signal=self.signal,objects=self.objects,signs=self.signs,history=self.history[::3],zone_time=self.zone_time,zone_elapsed=None if self.zone_start is None else self.t-self.zone_start,finished=self.finished,lap_count=self.lap_count,track=dict(width=self.track.w,height=self.track.h,bounds=self.track.bounds,finish_x=self.track.finish_x,stop_x=self.track.stop_x,zone_start_y=self.track.zone_start_y),vehicle=self.c['vehicle'],mode=self.mode)
        times = self.lap_times.copy()
        if self.lap_start is not None:
            times.setdefault(self.lap,self.t-self.lap_start)
        result.update(obstacle_mode=self.obstacle_mode,layout=self.layout,seed=self.seed,sync=self.sync(),scenario=self.scenario,flags=self.flags,auto_green=self.auto_green,
                      green_delay=self.events['green_after_stop_s'],lap_elapsed=times,
                      ir_total=self.ir_total,events=self.timeline,valid_route=self.valid_route,departures=self.departures)
        if include_paths:
            result.update(reference1=self.path[::3].tolist(),reference2=self.expert.path[::5].tolist())
        result.update(target=self.expert.target if self.mode=='demo' else None,
                      lateral_error=self.expert.error if self.mode=='demo' else None,
                      target_speed=self.expert.speed if self.mode=='demo' else None,
                      phase=self.expert.phase if self.mode=='demo' else None)
        if include_camera:
            result['camera']=self.preview()
        return result

def serve(port=8765,rate='realtime'):
    from runtime import Runner
    sim=RaceSim()
    runner=Runner(sim,rate)

    class Handler(BaseHTTPRequestHandler):
        protocol_version='HTTP/1.1'
        disable_nagle_algorithm=True

        def handle(self):
            try:
                super().handle()
            except (ConnectionResetError,BrokenPipeError,ConnectionAbortedError):
                # Chrome may close an idle keep-alive socket while paused.
                self.close_connection=True

        def log_message(self,*args):
            pass

        def reply(self,body,mime='application/json',status=200):
            self.send_response(status)
            self.send_header('Content-Type',mime)
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length',str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path=='/':
                self.reply((ROOT/'index.html').read_bytes(),'text/html; charset=utf-8')
            elif self.path.startswith('/map.png'):
                self.reply((ROOT/'maps/hy_rider_rgb.png').read_bytes(),'image/png')
            elif self.path in ('/state','/sensors','/sync','/view','/metrics'):
                self.request_state({})
            else:
                self.reply(b'Not found','text/plain',404)

        def do_POST(self):
            q=json.loads(self.rfile.read(int(self.headers.get('Content-Length','0'))))
            self.request_state(q)

        def request_state(self,q):
            try:
                runner.acquire()
                try:
                    data=self.dispatch(q)
                finally:
                    runner.release()
                # Encoding and writing the packet never holds the physics lock.
                packet=json.dumps(data,separators=(',',':'),allow_nan=False).encode()
            except Exception as exc:
                self.reply(json.dumps({'error':str(exc)}).encode(),status=400)
                return
            self.reply(packet)

        def dispatch(self,q):
            if self.path=='/sync':
                return sim.sync()
            if self.path=='/sensors':
                return sim.sensors()
            if self.path=='/reset':
                sim.track.layout(q.get('obstacles',sim.obstacle_mode),int(q.get('seed',1)))
                runner.pause('reset')
                sim.reset(q.get('lap',1),q.get('seed',1),q.get('obstacles',sim.obstacle_mode))
                runner.clear()
            elif self.path=='/automatic':
                sim.auto_green=bool(q['on']) and sim.events['green_after_stop_s'] is not None
            elif self.path=='/signal':
                sim.set_signal(q.get('color',{'red':'green','green':'yellow','yellow':'red'}[sim.signal]))
            elif self.path=='/record':
                sim.record(q.get('on',True))
            elif self.path=='/pause':
                runner.pause()
            elif self.path=='/clock':
                runner.configure(q['rate'])
            elif self.path=='/drive':
                runner.start(q['mode'],q.get('steering',90),q.get('speed',90))
            elif self.path=='/step':
                if runner.running:
                    raise ValueError('Pause the scheduler before synchronous stepping')
                for _ in range(max(1,min(10,int(q.get('steps',1))))):
                    sim.step(q.get('steering',90),q.get('speed',90),q.get('mode','manual'))
            elif self.path not in ('/state','/view','/metrics'):
                raise ValueError('unknown endpoint')
            if self.path=='/metrics' or q.get('compact'):
                return dict(runner.metrics(),elapsed=sim.t,mode=sim.mode,finished=sim.finished,
                            collision=sim.collision,mission=sim.mission,recording=bool(sim.log),
                            lap=sim.lap,signal=sim.signal,zone_time=sim.zone_time)
            full=self.path not in ('/view','/drive')
            data=sim.state(include_paths=full)
            data.update(runner.metrics())
            if not full:
                # The client keeps the static paths and event-independent map.
                data.pop('events',None)
                data['history']=data['history'][:]
            else:
                data['events']=sim.timeline[:]
            data['objects']=sim.objects[:]
            data['flags']=sim.flags.copy()
            data['lap_times']=sim.lap_times.copy()
            return data

    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    print(f'HY-RIDER F1TENTH simulator: http://127.0.0.1:{port}',flush=True)
    try:
        server.serve_forever()
    finally:
        runner.close()
        server.server_close()


def headless(args):
    from runtime import Runner
    sim=RaceSim()
    sim.reset(args.scenario,args.seed,args.obstacles)
    if args.record:
        sim.record(True)
    runner=Runner(sim,args.mode)
    try:
        with runner.condition:
            runner.start('demo')
        runner.done.wait()
        if runner.error:
            raise RuntimeError(runner.error)
        print(json.dumps(dict(runner.metrics(),sim_s=sim.t,laps=sim.lap_times,
                              zone_s=sim.zone_time,collision=sim.collision,departures=sim.departures,
                              state=sim.mission,layout=sim.layout,log=str(sim.log.path) if sim.log else None)))
        if not sim.finished or sim.collision:
            raise SystemExit(1)
    finally:
        runner.close()


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=8765);p.add_argument('--test',action='store_true')
    p.add_argument('--mode',choices=['realtime','fast'],default='realtime')
    p.add_argument('--headless',action='store_true')
    p.add_argument('--scenario',type=int,choices=[1,2,3],default=3)
    p.add_argument('--seed',type=int,default=1)
    p.add_argument('--obstacles',type=str.capitalize,choices=['Vehicle','Cone','Mixed','Random'])
    p.add_argument('--record',action='store_true')
    a=p.parse_args()
    if a.test:
        s=RaceSim();print('initial',s.pose(),len(s.scan.ranges),flush=True)
        outside_steps=0
        for i in range(1200):
            s.step(mode='demo');outside_steps+=int(s.outside)
            if s.collision or s.lap_count>=1:break
        print('test',i,s.pose(),s.t,s.lap_count,s.collision,'outside_steps',outside_steps,flush=True);s.frame.save(ROOT/'camera_preview.png');s.reset(2,7);print('mission',len(s.objects),s.pose(),flush=True)
    elif a.headless:headless(a)
    else:serve(a.port,a.mode)
