import numpy as np
from PIL import Image,ImageDraw,ImageFont
import math
from functools import lru_cache
from numba import njit


@njit(cache=True,nogil=True)
def _ground(tex,bg,fwd,right,down,cx,cy,c,s,margin,res):
    # Fuse the original float32 projection, bounds check and nearest-pixel lookup.
    ny,nx=tex.shape[:2]
    arr=bg.copy()
    for j in range(arr.shape[0]):
        if down[j,0]<=0:
            continue
        for i in range(arr.shape[1]):
            x=cx+fwd[j,i]*c+right[j,i]*s
            y=cy+fwd[j,i]*s-right[j,i]*c
            ix=int((x+margin)/res)
            iy=int(np.float32(ny-1)-(y+margin)/res)
            if 0<=ix<nx and 0<=iy<ny:
                for k in range(3):
                    arr[j,i,k]=tex[iy,ix,k]
    return arr


@njit(cache=True,nogil=True)
def bgr_image(rgb):
    result=np.empty(rgb.shape,dtype=np.uint8)
    for y in range(rgb.shape[0]):
        for x in range(rgb.shape[1]):
            for k in range(3):
                result[y,x,k]=rgb[y,x,2-k]
    return result


@lru_cache(maxsize=64)
def _font(size):
    for name in ('arial.ttf','/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'):
        try:
            return ImageFont.truetype(name,size)
        except OSError:
            pass
    return ImageFont.load_default()


class Camera:
    def __init__(self,c,track,texture):
        self.c=c
        self.t=track
        self.tex=np.array(texture)
        self.w,self.h=c['width'],c['height']
        f=self.w/(2*math.tan(math.radians(c['hfov_deg'])/2))
        K=np.asarray(c['K'] or [[f,0,self.w/2],[0,f,self.h/2],[0,0,1]]).reshape(3,3)
        self.fx,self.fy,self.cx,self.cy=K[0,0],K[1,1],K[0,2],K[1,2]
        self.pitch=math.radians(c['pitch_deg'])
        self.z=c['height_m']
        u,v=np.meshgrid(np.arange(self.w,dtype='f'),np.arange(self.h,dtype='f'))
        self.u=(u-self.cx)/self.fx
        self.v=(v-self.cy)/self.fy
        self.distortion=None
        if c.get('D'):
            import cv2
            # Map each distorted output pixel back to its rectified source.
            self.distortion=cv2.undistortPoints(np.dstack((u,v)),K,np.asarray(c['D'],float),P=K)
        self.forward=math.cos(self.pitch)-self.v*math.sin(self.pitch);self.down=math.sin(self.pitch)+self.v*math.cos(self.pitch)
        scale=self.z/np.maximum(self.down,1e-6)
        self.fwd=scale*self.forward
        self.right=scale*self.u
        self.bg=np.empty((self.h,self.w,3),dtype=np.uint8)
        self.bg[:]=(127,131,133)
        self.bg[self.down>0]=(77,80,81)

    def render(self,pose,objects,signal,signs=None):
        x,y,a=pose
        offset=self.t.c['lidar']['rear_axle_x']+self.c['ahead_of_lidar_m']
        cx=x+offset*math.cos(a)-self.c['left_m']*math.sin(a)
        cy=y+offset*math.sin(a)+self.c['left_m']*math.cos(a)
        z=self.z
        arr=_ground(self.tex,self.bg,self.fwd,self.right,self.down,np.float32(cx),np.float32(cy),
                    np.float32(math.cos(a)),np.float32(math.sin(a)),np.float32(self.t.m),np.float32(self.t.res))
        im=Image.fromarray(arr);d=ImageDraw.Draw(im)
        def project(px,py,pz):
            dx=px-cx;dy=py-cy;fwd=dx*math.cos(a)+dy*math.sin(a);r=dx*math.sin(a)-dy*math.cos(a);dv=z-pz;dep=fwd*math.cos(self.pitch)+dv*math.sin(self.pitch);vert=dv*math.cos(self.pitch)-fwd*math.sin(self.pitch)
            if dep<=.025:return None
            return (self.cx+self.fx*r/dep,self.cy+self.fy*vert/dep)
        things=list(objects)+list(signs or [])+[self.t.light()]
        for o in sorted(things,key=lambda q:-(q['x']-cx)**2-(q['y']-cy)**2):
            px,py=o['x'],o['y'];base=project(px,py,0);top=project(px,py,o['height']);
            if base is None or top is None:continue
            r=o.get('radius',o.get('width',.12)/2);left=project(px-r*math.sin(a),py+r*math.cos(a),0);right=project(px+r*math.sin(a),py-r*math.cos(a),0)
            if left is None or right is None:continue
            sz=max(2,abs(right[0]-left[0])/2);c=tuple(o.get('color',[230,230,230]));k=o['kind']
            if k=='cone':
                corners=[project(px+i*o['base']/2,py+j*o['base']/2,0)
                         for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
                if all(corners):d.polygon(corners,fill=c,outline=(35,40,45))
                rt=sz*o['top_diameter']/(2*r)
                d.polygon([left,right,(top[0]+rt,top[1]),(top[0]-rt,top[1])],fill=c)
            elif k=='car':
                self.vehicle(d,project,o,cx,cy,z)
            else:
                if k=='sign':
                    panel_x=o.get('panel_x',px);panel_y=o.get('panel_y',py)
                    center=project(panel_x,panel_y,o['height']-o['diameter']/2)
                    if center is None:continue
                    depth=((panel_x-cx)*math.cos(a)+(panel_y-cy)*math.sin(a))*math.cos(self.pitch)+(z-o['height']+o['diameter']/2)*math.sin(self.pitch)
                    sz=max(1,self.fx*o['diameter']/2/depth)
                    if (max(base[0],left[0],right[0],center[0]+sz)<-2 or
                            min(base[0],left[0],right[0],center[0]-sz)>self.w+2):
                        continue
                    overlay=Image.new('RGBA',im.size,(0,0,0,0));od=ImageDraw.Draw(overlay)
                    od.polygon([base,left,center],fill=(185,205,210,75));od.polygon([base,right,center],fill=(185,205,210,75))
                    od.line([base,center],fill=(180,200,205,100),width=max(1,int(sz*.12)))
                    im.paste(overlay,mask=overlay)
                    d.ellipse((center[0]-sz,center[1]-sz,center[0]+sz,center[1]+sz),fill=(249,249,240),outline=(225,36,35),width=max(2,int(sz*.18)))
                    font=_font(max(8,int(sz*.55)))
                    d.text((center[0],center[1]),o['label'],font=font,fill=(0,0,0),anchor='mm')
                else:
                    d.line([base,top],fill=(160,160,160),width=max(1,int(sz*.15)))
                    rr=max(1,sz*o['lamp']/o['width'])
                    pitch=2*rr*o['spacing']/o['lamp']
                    d.rectangle((top[0]-rr*1.3,top[1],top[0]+rr*1.3,top[1]+2*pitch+2.4*rr),fill=(20,20,20))
                    for i,(name,col) in enumerate(zip(('red','yellow','green'),[(235,40,32),(230,180,24),(35,235,80)])):
                        y0=top[1]+1.2*rr+i*pitch
                        d.ellipse((top[0]-rr,y0-rr,top[0]+rr,y0+rr),fill=col if signal==name else (62,62,55))
        if self.distortion is not None:
            import cv2
            im=Image.fromarray(cv2.remap(np.asarray(im),self.distortion,None,cv2.INTER_LINEAR))
        return im

    @staticmethod
    def vehicle(draw,project,o,cx,cy,cz):
        # Stationary car facing +X. Draw visible surfaces from far to near.
        x,y=o['x'],o['y']
        body=tuple(o['color'])
        dark=(32,38,43)
        length,width=o['length'],o['width']
        faces=[]
        def face(points,color):
            pts=[project(x+i,y+j,h) for i,j,h in points]
            if not all(pts):
                return
            dist=sum((x+i-cx)**2+(y+j-cy)**2 for i,j,h in points)/len(points)
            faces.append((dist,pts,color))
        def box(dx,dy,l,w,z1,z2,color):
            a,b=dx-l/2,dx+l/2
            u,v=dy-w/2,dy+w/2
            ring=[(a,u),(b,u),(b,v),(a,v)]
            if z2<cz:
                face([(i,j,z2) for i,j in ring],tuple(min(255,k+22) for k in color))
            for idx,visible in enumerate((cy<y+u,cx>x+b,cy>y+v,cx<x+a)):
                if visible:
                    i,j=ring[idx]
                    k,m=ring[(idx+1)%4]
                    face([(i,j,z1),(k,m,z1),(k,m,z2),(i,j,z2)],color)
        rear=-length/2+o['rear_overhang']
        for axle in (rear,rear+o['wheelbase']):
            for side in (-1,1):
                box(axle,side*o['track_width']/2,o['wheel_diameter'],.03,0,o['wheel_diameter'],dark)
        box(0,0,length,width,.043,o['hood_height'],body)
        box(.055,0,.16,width,o['hood_height'],o['roof_height'],body)
        box(.055,0,.161,width+.001,.146,.198,(39,67,80))
        for side in (-1,1):
            box(-length/2,side*.064,.005,.031,.071,.094,(231,52,36))
        box(-length/2,0,.006,.065,.065,.09,(235,236,224))
        dx,dy=o['turret_dx'],o['turret_dy']
        box(dx,dy,o['mount_length'],o['mount_width'],o['roof_height'],o['turret_bottom'],dark)
        r=o['turret_diameter']/2
        ring=[(dx+r*math.cos(i*math.pi/8),dy+r*math.sin(i*math.pi/8)) for i in range(16)]
        for a,b in zip(ring,ring[1:]+ring[:1]):
            face([(*a,o['turret_bottom']),(*b,o['turret_bottom']),(*b,o['height']),(*a,o['height'])],(49,54,61))
        for _,pts,color in sorted(faces,key=lambda f:-f[0]):
            draw.polygon(pts,fill=color,outline=dark)
