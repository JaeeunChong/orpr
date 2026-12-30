"""ROS-free messages, horizontal ray intersections and command watchdog."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Stamp:
    sec: int
    nanosec: int


@dataclass(frozen=True)
class Header:
    frame_id: str
    stamp: Stamp


def header(frame, t):
    return Header(frame, Stamp(*divmod(round(t*1e9), 10**9)))


@dataclass(frozen=True)
class LaserScan:
    header: Header
    angle_min: float
    angle_max: float
    angle_increment: float
    time_increment: float
    scan_time: float
    range_min: float
    range_max: float
    ranges: tuple
    intensities: tuple = ()


def translate(pose, forward, left=0):
    x,y,a = pose
    c,s = math.cos(a),math.sin(a)
    return x+forward*c-left*s, y+forward*s+left*c, a


def slice_radius(o,z):
    if z > o['height']:
        return None
    if o['kind']=='cone':
        return o['radius']+(o['top_diameter']/2-o['radius'])*z/o['height']
    if o['kind']=='sign':
        return o['diameter']/2
    return o['width']/2


def section(o,z):
    # All section positions are in world metres, collision geometry stays on o.
    r=slice_radius(o,z)
    if r is None or z<0:
        return None
    x,y=o['x'],o['y']
    if o['kind']=='car':
        if z>o['roof_height']:
            x+=o['turret_dx']
            y+=o['turret_dy']
            if z>=o['turret_bottom']:
                return dict(shape='circle',x=x,y=y,radius=o['turret_diameter']/2)
            return dict(shape='box',x=x,y=y,length=o['mount_length'],width=o['mount_width'])
        if z>o['hood_height']:
            return dict(shape='box',x=x+.055,y=y,length=.16,width=o['width'])
        return dict(shape='box',x=x,y=y,length=o['length'],width=o['width'])
    return dict(shape='circle',x=x,y=y,radius=r)


def scan_at(rear, objects, cfg, t):
    x,y,a = translate(rear,cfg['rear_axle_x'],cfg['left_m'])
    hz = cfg['hz']
    inc = cfg['angle_increment']
    n = cfg['beams'] or round(math.tau/inc if inc else cfg['samples_per_second']/hz)
    inc = inc or math.tau/n
    if abs(n*inc-math.tau)>inc:
        raise ValueError('LiDAR beam count and increment must span 360 degrees')
    start = cfg['angle_min']
    angles = a+start+inc*np.arange(n)-math.radians(cfg['front_deg'])
    dx,dy = np.cos(angles),np.sin(angles)
    result = np.full(n,np.inf)
    for o in objects:
        part=section(o,cfg['height_m'])
        if part is None:
            continue
        px,py = part['x']-x,part['y']-y
        if part['shape']=='box':
            # Axis-aligned rectangular section. Intersect the two axis slabs.
            near,far = -np.inf,np.inf
            for p,v,h in [(px,dx,part['length']/2),(py,dy,part['width']/2)]:
                v = np.where(abs(v)<1e-12,1e-12,v)
                near = np.maximum(near,p/v-h/abs(v))
                far = np.minimum(far,p/v+h/abs(v))
            hit = np.where(far>=near,near,np.inf)
        else:
            r=part['radius']
            dot = px*dx+py*dy
            disc = r*r-(px*dy-py*dx)**2
            hit = np.where(disc>=0,dot-np.sqrt(np.maximum(0,disc)),np.inf)
        result = np.minimum(result,np.where(hit>=0,hit,np.inf))
    lo,hi = cfg['range_min'],cfg['range_max']
    result[(result<lo)|(result>hi)] = np.inf
    return LaserScan(header('laser',t),start,start+(n-1)*inc,inc,0.,1/hz,lo,hi,tuple(result.tolist()))


class Bridge:
    def __init__(self, cfg):
        self.timeout = cfg['timeouts']
        self.delta = cfg['vehicle']['steering_command_delta']
        self.at = -math.inf
        self.stop('startup')

    def stop(self, reason):
        self.command = (90,90)
        self.state = reason
        return self.command

    @property
    def status(self):
        return f'{self.state} | steer={self.command[0]} speed={self.command[1]}'

    def send(self, t, steer, speed, state):
        target = min(135,max(45,round(steer)))
        prev = self.command[0]
        steer = max(prev-self.delta,min(prev+self.delta,target))
        self.command = int(steer),int(min(119,max(90,round(speed))))
        self.at,self.state = t,str(state)
        return self.command

    def read(self,t):
        if self.command!=(90,90) and t-self.at>self.timeout['motor']:
            return self.stop('motor_timeout')
        return self.command

    def control(self,t,image,scan,received,fn):
        for name in ('camera','lidar'):
            if t-received[name]>self.timeout[name]:
                return self.stop('waiting_'+name)
        try:
            return self.send(t,*fn(image.copy(),scan))
        except Exception as exc:
            return self.stop('error '+type(exc).__name__)


def scan_json(scan):
    from dataclasses import asdict
    data = dict(vars(scan),header=asdict(scan.header))
    data['ranges'] = [d if math.isfinite(d) else None for d in scan.ranges]
    return data
