"""Ground-truth reference generation and control for the demo only."""
import math
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from evaluation import clearance


def resample(points,step=.01):
    d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    keep=np.r_[True,np.diff(d)>1e-7]
    return CubicSpline(d[keep],points[keep])(np.arange(0,d[-1],step))


def arc(x,y,r,start,end):
    a=np.linspace(start,end,32)
    return np.c_[x+r*np.cos(a),y+r*np.sin(a)]


def line(a,b):
    return np.linspace(a,b,max(3,int(math.dist(a,b)/.04)))


def reference(s,dx=0.,dy=0.):
    tr=s.track
    half=tr.l/2
    top=tr.h-half
    bottom=tr.b+half
    radius=tr.r-half
    cones=np.array([(o['x'],o['y']) for o in s.full if o['kind']=='cone' and o.get('role')!='passing'])
    # Pair opposite markers along the two rows, leaving extra outer bend markers.
    mid=(cones[:9]+cones[[9,10,11,12,13,14,18,19,20]])/2
    entry=mid[1,0]
    yexit=mid[7,1]+.012+dy
    bend=mid[4,0]-.044+dx
    turn=.55
    merge=.497
    # Rounded entry, slight S between the gates, then left-lane merge.
    points=[line((tr.stop_x,top),(entry+turn,top)),
            arc(entry+turn,top-turn,turn,math.pi/2,math.pi),
            [[mid[2,0]+.048,mid[2,1]],[mid[3,0],mid[3,1]]],
            arc(bend-.69,yexit+.69,.69,0,-math.pi/2),
            line((bend-.69,yexit),(half+merge,yexit)),
            arc(half+merge,yexit-merge,merge,math.pi/2,math.pi),
            np.linspace((half,yexit-merge),(half,tr.b+tr.r),6),
            arc(tr.r,tr.b+tr.r,radius,math.pi,1.5*math.pi)]
    # Reserve each footprint before interpolating through the free gaps.
    obstacles=sorted(s.obstacles,key=lambda o:o['x'])
    x=np.linspace(tr.r,tr.w-tr.r,180)
    lower=np.zeros_like(x)
    last=tr.start+.02
    previous=0
    for obj in obstacles+[None]:
        lane=int(obj is not None and obj['y']>tr.b)
        if obj is None:
            end=tr.end-.02
        else:
            half_length=obj.get('length',obj.get('base'))/2
            reserve=max(.045,half_length-s.c['vehicle']['width']/2)
            end=obj['x']-reserve
        if lane!=previous:
            if end<=last:
                raise ValueError('Insufficient longitudinal gap between passing obstacles')
            span=min(1.30,end-last)
            start=(last+end-span)/2
            t=np.clip((x-start)/span,0,1)
            lower+=(lane-previous)*(.5-.5*np.cos(np.pi*t))
        if obj is not None:
            last=obj['x']+reserve
        previous=lane
    points.extend([np.c_[x,bottom-(tr.b-.055)*lower],
                   arc(tr.w-tr.r,tr.b+tr.r,radius,-math.pi/2,0),
                   line((tr.w-half,tr.b+tr.r),(tr.w-half,tr.h-tr.r)),
                   arc(tr.w-tr.r,tr.h-tr.r,radius,0,math.pi/2),
                   line((tr.w-tr.r,top),(tr.finish_x-.68,top))])
    raw=resample(np.vstack(points),.005)
    # Smooth the curvature changes at arc joins before arc-length sampling.
    return resample(gaussian_filter1d(raw,24,axis=0,mode='nearest'))


def plan(s):
    # Score a small family of smooth bends against the actual square bases.
    # Separating-axis gap is a conservative lower bound on corner clearance.
    v=s.c['vehicle']
    limit=math.tan(math.radians(v['max_steer_deg']))/v['wheelbase']
    cones=[o for o in s.full if o['kind']=='cone' and o.get('role')!='passing']
    centres=np.array([(o['x'],o['y']) for o in cones])
    bases=np.array([o['base']/2 for o in cones])
    l,w=v['length']/2,v['width']/2
    best=-math.inf
    for dx in (0.,-.012,.012):
        for dy in (0.,.010,-.010,.019,-.019):
            path=reference(s,dx,dy)
            heading=np.unwrap(np.arctan2(*np.gradient(path,axis=0).T[::-1]))
            turn=np.max(abs(np.gradient(heading,.01)))
            c=np.cos(heading[:510,None])
            d=np.sin(heading[:510,None])
            x,y=np.moveaxis(path[:510,None,:]-centres,-1,0)
            gap=np.maximum.reduce([abs(x)-l*abs(c)-w*abs(d)-bases,
                                   abs(y)-l*abs(d)-w*abs(c)-bases,
                                   abs(x*c+y*d)-l-bases*(abs(c)+abs(d)),
                                   abs(y*c-x*d)-w-bases*(abs(c)+abs(d))])
            score=gap.min()-max(0,turn-limit)-.08*(abs(dx)+abs(dy))
            if score>best:
                best,chosen=score,path
    return chosen


class Expert:
    def __init__(self,s):
        self.path=plan(s)
        self.index=0
        self.target=None
        self.local=None
        self.error=self.speed=0.
        self.phase='lane_following'
        self.d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(self.path,axis=0),axis=1))]
        self.k=np.gradient(np.unwrap(np.arctan2(*np.gradient(self.path,axis=0).T[::-1])),self.d)
        tr=s.track
        # The virtual IR emitter is ahead of the vehicle centre.
        offset=s.events['ir_from_rear']-s.center
        self.ir40=self.d[self.closest((tr.w-tr.l/2,tr.zone_start_y-offset))]
        self.ir80=self.d[self.closest((tr.stop_x+offset,tr.h-tr.l/2))]
        self.stop_at=self.ir80+tr.stop_x+offset-(tr.finish_x-.12)

    def closest(self,point):
        return int(np.argmin(np.sum((self.path-point)**2,axis=1)))

    def waypoint(self,s,target,point,tangent):
        self.target=np.asarray(target).tolist()
        x,y,a=s.rear()
        dx,dy=target-[x,y]
        self.local=[dx*math.cos(a)+dy*math.sin(a),dy*math.cos(a)-dx*math.sin(a)]
        dx,dy=np.array(s.pose()[:2])-point
        self.error=float((tangent[0]*dy-tangent[1]*dx)/max(math.hypot(*tangent),1e-8))

    def command(self,s):
        x,y,a=s.pose()
        tr=s.track
        v=s.c['vehicle']
        speed=abs(s.obs['linear_vels_x'][0])
        if not self.index:
            # Exclude the overlapping final straight on a standing start.
            self.index=int(np.argmin(np.linalg.norm(self.path[:110]-[x,y],axis=1)))
        lo=max(0,self.index-3)
        i=lo+int(np.argmin(np.linalg.norm(self.path[lo:self.index+40]-[x,y],axis=1)))
        self.index=i
        u=self.d[i]
        curvature=max(abs(self.k[i:i+36]))
        desired=.47/(1+.16*curvature)
        look=.18+.18*speed
        self.phase='lane_following'
        if u<4.65:
            # Clearance governor in addition to the curvature preview.
            # At 20 mm the ceiling is 0.27 m/s, falling to 0.19 m/s at contact.
            desired=min(.31/(1+.20*curvature),.19+4*clearance(s))
            look=.145+.13*speed
            self.phase=('signal_start' if u<.73 else 'cone_entry' if u<1.7 else
                        'cone_corridor' if u<3.9 else 'track_return')
        elif y<1 and tr.start-.3<x<tr.end+.3:
            self.phase='lane_change' if curvature>.2 or abs(math.sin(a))>.06 else 'obstacle_avoidance'
            desired=.35/(1+.22*curvature)
            look=.15+.13*speed
        if u>=self.ir40-.45 and s.zone_time is None:
            self.phase='speed_control'
            elapsed=0 if s.zone_start is None else s.t-s.zone_start
            remaining=self.ir80-max(u,self.ir40)
            desired=np.clip(remaining/max(.05,s.events['zone_target_s']-elapsed),.18,.38)
        if s.zone_time is not None:
            self.phase='finish'
            desired=min(.46,math.sqrt(1.5*max(0,self.stop_at-u)))
            if self.stop_at-u<.012:
                desired=0.
        j=min(len(self.d)-1,np.searchsorted(self.d,u+look))
        target=self.path[j]
        self.waypoint(s,target,self.path[i],self.path[min(i+1,len(self.d)-1)]-self.path[max(0,i-1)])
        # Below 0.5 m/s Gym integrates its internal reference point kinematically.
        gx,gy=x-(s.center-s.lr)*math.cos(a),y-(s.center-s.lr)*math.sin(a)
        dx,dy=target-[gx,gy]
        steer=math.atan2(2*v['wheelbase']*(dy*math.cos(a)-dx*math.sin(a)),dx*dx+dy*dy)
        self.speed=float(desired)
        if desired==0:
            return 90,90
        return 90-45*steer/math.radians(v['max_steer_deg']),90+29*desired/v['max_speed']
