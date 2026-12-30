"""Geometry used by race evaluation, never by the participant algorithm."""
import math
import numpy as np


def footprint(pose,v):
    x,y,a=pose
    c,s=math.cos(a),math.sin(a)
    l,w=v['length']/2,v['width']/2
    return np.array([(x+i*c-j*s,y+i*s+j*c) for i,j in [(l,w),(l,-w),(-l,-w),(-l,w)]])


def corridor(s):
    # Close both open ends against the original inner lane lines.
    tr=s.track
    p=[(o['x'],o['y']) for o in s.full[:21]]
    return np.array([(p[0][0],tr.h),*p[:9],(0,p[8][1]),(0,p[20][1]),
                     *p[20:8:-1],(p[9][0],tr.h)])


def inside_polygon(poly,x,y):
    inside=False
    ax,ay=poly[-1]
    for bx,by in poly:
        if (ay>y)!=(by>y) and x<(bx-ax)*(y-ay)/(by-ay)+ax:
            inside=not inside
        ax,ay=bx,by
    return inside


def outside(s):
    tr=s.track
    corners=footprint(s.pose(),s.c['vehicle'])
    # Include mid-edge points for transitions across the end of the dashed lane.
    for x,y in np.vstack((corners,(corners+np.roll(corners,1,axis=0))/2)):
        if tr.legal(x,y) and (s.lap==2 or y>=tr.b):
            continue
        if (s.lap==2 and s.crossed_start and s.mission in
                ('LAP2_RUNNING','LAP2_CONE_ZONE','LAP2_CONE_PASS','LAP2_TRACK_RETURN')
                and inside_polygon(s.corridor,x,y)):
            continue
        return True
    return False


def clearance(s,objects=None):
    """Exact minimum separation of disjoint rectangles via both vertex sets."""
    x,y,a=s.pose()
    v=s.c['vehicle']
    c,sn=math.cos(a),math.sin(a)
    best=math.inf
    for o in s.objects if objects is None else objects:
        ox,oy=o['x'],o['y']
        w=o.get('width',o.get('base'))/2
        l=o.get('length',o.get('base'))/2
        if math.hypot(x-ox,y-oy)>best+math.hypot(w,l)+math.hypot(v['width'],v['length'])/2:
            continue
        for px,py in footprint((x,y,a),v):
            best=min(best,math.hypot(max(abs(px-ox)-l,0),max(abs(py-oy)-w,0)))
        for i in (-l,l):
            for j in (-w,w):
                dx,dy=ox+i-x,oy+j-y
                best=min(best,math.hypot(max(abs(dx*c+dy*sn)-v['length']/2,0),
                                         max(abs(dy*c-dx*sn)-v['width']/2,0)))
    return 0. if s.collision else best
