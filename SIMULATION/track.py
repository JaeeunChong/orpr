import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml
ROOT=Path(__file__).resolve().parent

def load_config():
    return yaml.safe_load((ROOT/'config.yaml').read_text())

class Track:
    def __init__(self,c):
        self.c=c; t=c['track']; self.w=t['outer_width'];self.h=t['outer_height'];self.l=t.get('straight_lane_width',t.get('lane_width',.365));self.cl=t['curve_lane_width'];self.b=t['passing_lane_width'];self.r=t.get('outer_corner_radius',t.get('curve_radius',1.105));self.inner_r=t['inner_corner_radius'];self.m=t['margin'];self.res=t['resolution'];self.start=t['passing_start_ratio']*self.w;self.end=t['passing_end_ratio']*self.w
        self.nx=math.ceil((self.w+2*self.m)/self.res);self.ny=math.ceil((self.h+2*self.m)/self.res);self.bounds=(-self.m,-self.m,self.nx*self.res-self.m,self.ny*self.res-self.m)
        self.finish_x=self.w*t['start_line_x_ratio'];self.stop_x=self.w*.45;self.zone_start_y=(self.h+self.b)*.5
        self.start_front_gap=t['start_front_gap'];self.start_y_offset=t['start_y_offset'];self.start_board_offset=t['start_board_offset']
        self.start_x=self.finish_x+self.start_front_gap+self.c['vehicle']['length']/2;self.start_y=self.h-self.l/2+self.start_y_offset;self.start_theta=math.pi;self.start_pose=(self.start_x,self.start_y,self.start_theta)
        self.path=self.roundrect(self.l/2);self.path=np.roll(self.path,-np.argmin(np.linalg.norm(self.path-[self.start_x,self.start_y],axis=1)),axis=0)
    def roundrect(self,d):
        r=self.r-d;x0=d;x1=self.w-d;y0=self.b+d;y1=self.h-d
        def arc(cx,cy,a):return [(cx+r*math.cos(math.radians(q)),cy+r*math.sin(math.radians(q))) for q in np.linspace(a,a+90,45)]
        def segment(p,q):
            n=max(1,int(math.dist(p,q)/.025));return list(np.linspace(p,q,n,endpoint=False))
        br=arc(x1-r,y0+r,-90);tr=arc(x1-r,y1-r,0);tl=arc(x0+r,y1-r,90);bl=arc(x0+r,y0+r,180)
        out=[];out.extend(br);out.extend(segment((x1,y0+r),(x1,y1-r)));out.extend(tr);out.extend(segment((x1-r,y1),(x0+r,y1)));out.extend(tl);out.extend(segment((x0,y1-r),(x0,y0+r)));out.extend(bl);out.extend(segment((x0+r,y0),(x1-r,y0)))
        return np.array(out)
    def pix(self,p):return ((p[0]+self.m)/self.res,self.ny-1-(p[1]+self.m)/self.res)
    def line(self,d,points,color,width):d.line([self.pix(p) for p in points],fill=color,width=max(1,round(width/self.res)),joint='curve')
    def draw(self):
        # Rasterize thin lines at 2.5 mm before resampling to the map grid.
        from copy import copy
        canvas=copy(self)
        canvas.nx*=4
        canvas.ny*=4
        canvas.res/=4
        return canvas._paint().resize((self.nx,self.ny),Image.Resampling.BOX)

    def _paint(self):
        im=Image.new('RGB',(self.nx,self.ny),(77,80,81));d=ImageDraw.Draw(im);d.rectangle([self.pix((-.25,self.h+.25)),self.pix((self.w+.25,-.25))],fill=(31,30,31))
        outer=self.roundrect(0); inner=self.roundrect(self.l); lw=self.c['track']['line_width'];white=(245,245,240)
        # lower straight outer marking replaced by dashed centre line in passing segment
        for p,q in zip(outer,np.roll(outer,-1,axis=0)):
            if abs(p[1]-self.b)<.015 and abs(q[1]-self.b)<.015 and self.start<=(p[0]+q[0])/2<=self.end:continue
            self.line(d,[p,q],white,lw)
        self.line(d,[*inner,inner[0]],white,lw)
        self.line(d,[(self.start,self.b),(self.start,0),(self.end,0),(self.end,self.b)],white,lw)
        for x in np.arange(self.start,self.end,.22):self.line(d,[(x,self.b),(min(x+.12,self.end),self.b)],(242,196,49),lw)
        self.line(d,[(self.stop_x,self.h-self.l),(self.stop_x,self.h)],white,lw)
        self.line(d,[(self.w-self.l,self.zone_start_y),(self.w,self.zone_start_y)],white,lw)
        self.line(d,[(self.finish_x,self.h-self.l),(self.finish_x,self.h)],white,lw)
        board_x=self.finish_x+self.start_board_offset
        for j in range(8):
            for i in range(2):
                if (i+j)%2==0:
                    x=board_x+i*self.l/8;y=self.h-self.l+j*self.l/8;d.rectangle([self.pix((x,y+self.l/8)),self.pix((x+self.l/8,y))],fill=white)
        return im
    def layout(self,mode,seed):
        mode=(mode or self.c['passing_obstacles']['mode']).capitalize()
        modes=['Vehicle','Cone','Mixed']
        if mode=='Random':
            # Separate stream so mode selection cannot shift the existing coordinates.
            return str(np.random.default_rng([seed,351]).choice(modes))
        if mode not in modes:
            raise ValueError('Unknown obstacle mode')
        return mode

    def objects(self,lap,seed,mode=None):
        rng=np.random.default_rng(seed);a=[];m=self.c['mission'];rr=m['cone_radius'];hh=m['cone_height'];base=m['cone_base'];green=tuple(m['green_cone_color']);red=tuple(m['red_cone_color'])
        points=np.asarray(m['lava_points'],dtype=float)
        red_y=m['red_cone_y']
        # The red cone always follows the same entrance marker.
        if lap==2 and seed!=1:
            jitter=m['lava_random_jitter']
            points=points+rng.uniform(-jitter,jitter,points.shape)
            rng.random()  # Preserve the seeded car positions.
        red_x=float(points[m['red_align_index'],0])
        for x,y in points:
            a.append(dict(kind='cone',x=float(x),y=float(y),top_diameter=m["cone_top_diameter"],radius=rr,base=base,height=hh,color=list(green)))
        if lap==2:
            a.append(dict(kind='cone',role='red_marker',x=red_x,y=red_y,top_diameter=m["cone_top_diameter"],radius=rr,base=base,height=hh,color=list(red)))
            cfg=self.c['passing_obstacles']
            layout=self.layout(mode,seed)
            v=self.c['vehicle']
            for i,(lo,hi) in enumerate(cfg['x_ratios']):
                x=float(rng.uniform(self.w*lo,self.w*hi))
                y=self.b+self.l/2 if (i+seed)%2==0 else self.b/2
                common=dict(x=x,y=y,role='passing',slot=i)
                if layout=='Cone' or (layout=='Mixed' and (i+seed//2)%2==1):
                    a.append(dict(common,kind='cone',radius=rr,top_diameter=m['cone_top_diameter'],
                                  height=hh,base=base,color=cfg['cone_color']))
                else:
                    keys=('platform','length','width','height','wheelbase','track_width',
                          'front_overhang','rear_overhang','wheel_diameter','roof_height','hood_height')
                    a.append(dict(common,kind='car',color=cfg['vehicle_color'],
                                  turret_dx=self.c['lidar']['rear_axle_x']-(v['length']/2-v['rear_overhang']),
                                  turret_dy=self.c['lidar']['left_m'],
                                  **{k:v[k] for k in keys},
                                  **{k:cfg[k] for k in ('turret_diameter','turret_bottom','mount_width','mount_length')}))
        return a
    def light(self):
        cfg=self.c['signal']
        return dict(cfg,kind='signal',x=self.finish_x+cfg['finish_dx'],y=self.h+cfg['outside_m'])

    def signs(self):
        out=[]
        for label,cfg in self.c['signs'].items():
            if str(label)=='80':
                cfg=dict(cfg,x=self.stop_x,panel_x=self.stop_x,y=cfg['panel_y'])
            out.append(dict(kind='sign',x=float(cfg['x']),y=float(cfg['y']),panel_x=float(cfg['panel_x']),panel_y=float(cfg['panel_y']),diameter=float(cfg['diameter']),height=float(cfg['height']),label=str(cfg['label']),color=[249,249,240]))
        return out
    def generate(self,lap=1,seed=1,objects=None):
        folder=ROOT/'maps';folder.mkdir(exist_ok=True);texture=self.draw();texture.save(folder/'hy_rider_rgb.png')
        # Gym integration map only. Physical contacts and laser slices are independent.
        occ=Image.new('L',texture.size,255)
        occ.save(folder/'hy_rider.png');(folder/'hy_rider.yaml').write_text(yaml.safe_dump(dict(image='hy_rider.png',resolution=self.res,origin=[-self.m,-self.m,0.0],negate=0,occupied_thresh=.65,free_thresh=.196)))
        return folder/'hy_rider',texture
    def legal(self,x,y):
        def inside(x,y,d,r):
            x0=d;x1=self.w-d;y0=self.b+d;y1=self.h-d
            if not (x0<=x<=x1 and y0<=y<=y1):return False
            cx=min(max(x,x0+r),x1-r);cy=min(max(y,y0+r),y1-r)
            return (x-cx)**2+(y-cy)**2<=r*r+1e-9
        outer=inside(x,y,0,self.r);inner=inside(x,y,self.l,self.inner_r)
        return (outer and not inner) or (self.start<=x<=self.end and 0<=y<=self.b)

if __name__=='__main__':Track(load_config()).generate()
