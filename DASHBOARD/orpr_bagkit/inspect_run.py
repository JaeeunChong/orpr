"""Offline bag audit. Does not import ROS, start nodes, or publish any messages."""
import argparse
from collections import defaultdict
import csv
from contextlib import ExitStack
import io
import json
from pathlib import Path
import shutil
import sys
import numpy as np
from PIL import Image
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from field import save, CAMERA

def image_of(msg,typ):
    if typ.endswith('/CompressedImage'):
        if 'compresseddepth' in msg.format.lower():
            raise ValueError('compressedDepth 미지원')
        return Image.open(io.BytesIO(msg.data.tobytes())).convert('RGB')
    enc=msg.encoding.lower()
    channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1}.get(enc)
    if not channels:
        raise ValueError('지원하지 않는 encoding '+enc)
    pixels=msg.data.reshape(msg.height,msg.step)[:,:msg.width*channels].reshape(msg.height,msg.width,channels)
    pixels=pixels[:,:,:3]
    if enc.startswith('bgr'):
        pixels=pixels[:,:,::-1]
    if channels==1:
        pixels=pixels[:,:,0]
    return Image.fromarray(pixels).convert('RGB')

def stats(stamps):
    out={'count':len(stamps)}
    if len(stamps)>1:
        d=np.diff(np.array(stamps,dtype=np.int64))/1e6
        med=float(np.median(d))
        out.update(mean_hz=round(1000/float(d.mean()),3) if d.mean()>0 else None,
                   median_ms=round(med,3),p95_gap_ms=round(float(np.percentile(d,95)),3),
                   max_gap_ms=round(float(d.max()),3),backwards=int((d<0).sum()),
                   repeated=int((d==0).sum()),gaps_over_1_8x_median=int((d>1.8*med).sum()) if med>0 else None)
    return out

import math
from finals import motor_message
from sensor_status import battery_state, diagnostic_state

def analyze(run,out,center=None,before=5,after=3,roi=(0,.5,1,1),distro='humble',every=1):
    if not (0<=roi[0]<roi[2]<=1 and 0<=roi[1]<roi[3]<=1 and every>0 and before>=0 and after>=0):
        raise ValueError('ROI, every, before, after 범위를 확인하세요.')
    cfg=json.loads((run/'profile.json').read_text(encoding='utf8'))
    roles=cfg['roles']
    front=math.radians(cfg.get('lidar_front_deg',0))
    half=cfg.get('front_half_deg',15)
    cam=roles.get('camera')
    scan=roles.get('scan')
    store=get_typestore(Stores('ros2_'+distro.lower()))
    counts=defaultdict(list)
    headers=defaultdict(list)
    errors=defaultdict(int)
    badstamp=defaultdict(int)
    frame_count=0
    with Reader(run/'bag') as rd, ExitStack() as stack:
        origin=rd.start_time
        if rd.message_count==0:
            raise ValueError('빈 bag입니다.')
        duration=(rd.end_time-origin)/1e9
        if center is not None and not 0<=center<=duration:
            raise ValueError(f'구간이 녹화 범위 밖입니다. 0~{duration:.3f}초')
        start=origin if center is None else origin+int(max(0,center-before)*1e9)
        stop=None if center is None else origin+int((center+after)*1e9)+1
        out.mkdir(parents=True,exist_ok=False)
        if center is not None:
            (out/'frames').mkdir()
            (out/'scans').mkdir()
        def writer(name,cols):
            w=csv.writer(stack.enter_context((out/name).open('w',encoding='utf8',newline='')))
            w.writerow(cols.split())
            return w
        fw=writer('frames.csv','bag_s receipt_ns header_ns frame_id width height encoding roi_y_mean roi_y_ge250_pct roi_y_le5_pct file')
        sw=writer('scans.csv','bag_s receipt_ns header_ns frame_id valid_count min_valid_m angle_min angle_increment scan_time time_increment range_min range_max file')
        tw=writer('timeline.csv','bag_s receipt_ns topic msgtype header_ns payload_bytes')
        logs=stack.enter_context((out/'debug.jsonl').open('w',encoding='utf8'))
        points_out=stack.enter_context((out/'lidar.jsonl').open('w',encoding='utf8'))
        sectors=writer('sectors.csv','bag_s header_ns frame_id left_front_m front_m right_front_m')
        for conn,t,raw in rd.messages(start=start,stop=stop):
            typ,n=conn.msgtype,conn.topic
            elapsed=round((t-origin)/1e9,9)
            counts[n].append(t)
            stamp=None
            try:
                if (typ=='std_msgs/msg/Int16MultiArray' and n==roles.get('cmd_requested')) or (typ=='sensor_msgs/msg/BatteryState' and n==roles.get('battery')) or (typ=='diagnostic_msgs/msg/DiagnosticArray' and n==roles.get('diagnostics')) or typ in CAMERA and n==cam or typ=='sensor_msgs/msg/LaserScan' and n==scan or typ=='std_msgs/msg/String' and n in roles.values() or typ=='rcl_interfaces/msg/Log' and n==roles.get('rosout'):
                    msg=store.deserialize_cdr(raw,typ)
                    if hasattr(msg,'header'):
                        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                        if stamp>0:
                            headers[n].append(stamp)
                        else:
                            badstamp[n]+=1
                    if typ=='std_msgs/msg/Int16MultiArray':
                        value=motor_message(msg.data)
                        logs.write(json.dumps(dict(bag_s=elapsed,receipt_ns=t,topic=n,data=value))+'\n')
                    elif typ in ('sensor_msgs/msg/BatteryState','diagnostic_msgs/msg/DiagnosticArray'):
                        value=battery_state(msg) if typ.endswith('/BatteryState') else diagnostic_state(msg)
                        logs.write(json.dumps(dict(bag_s=elapsed,receipt_ns=t,topic=n,data=value),ensure_ascii=False)+'\n')
                    elif typ in CAMERA:
                        im=image_of(msg,typ)
                        w,h=im.size
                        box=[round(x*v) for x,v in zip(roi,[w,h,w,h])]
                        y=np.asarray(im.crop(box).convert('L'))
                        if not y.size:
                            raise ValueError('empty roi')
                        name=''
                        if center is not None and frame_count%every==0:
                            name=f'frames/{frame_count:06d}_{t}.png'
                            im.save(out/name,compress_level=2)
                        fw.writerow([elapsed,t,stamp,msg.header.frame_id,w,h,getattr(msg,'encoding',getattr(msg,'format','')),
                                     round(float(y.mean()),3),round(float((y>=250).mean()*100),4),round(float((y<=5).mean()*100),4),name])
                        frame_count+=1
                    elif typ=='sensor_msgs/msg/LaserScan':
                        r=msg.ranges
                        mask=np.isfinite(r)&(r>0)&(r>=msg.range_min)&(r<=msg.range_max)
                        valid=r[mask]
                        idx=np.flatnonzero(mask&(r<=4.0))
                        angle=msg.angle_min+idx*msg.angle_increment-front
                        dist=r[idx].astype(float)
                        xy=np.column_stack((-np.sin(angle)*dist,np.cos(angle)*dist))
                        points_out.write(json.dumps(xy.ravel().round(3).tolist(),separators=(',',':'))+'\n')
                        bearing=np.degrees(np.arctan2(xy[:,0],xy[:,1]))
                        bins=[(bearing>=-90)&(bearing<-half),np.abs(bearing)<=half,(bearing>half)&(bearing<=90)]
                        sectors.writerow([elapsed,stamp,msg.header.frame_id]+[round(float(dist[m].min()),4) if m.any() else None for m in bins])
                        name=''
                        if center is not None:
                            name=f'scans/{len(counts[n]):06d}_{t}.npz'
                            np.savez(out/name,ranges=r,intensities=msg.intensities)
                        sw.writerow([elapsed,t,stamp,msg.header.frame_id,len(valid),float(valid.min()) if len(valid) else None,
                                     msg.angle_min,msg.angle_increment,msg.scan_time,msg.time_increment,msg.range_min,msg.range_max,name])
                    elif typ=='rcl_interfaces/msg/Log':
                        if msg.level>=20:
                            value=dict(level=int(msg.level),node=msg.name,message=msg.msg,stamp_ns=msg.stamp.sec*10**9+msg.stamp.nanosec)
                            logs.write(json.dumps(dict(bag_s=elapsed,receipt_ns=t,topic=n,data=value),ensure_ascii=False)+'\n')
                    else:
                        try:
                            value=json.loads(msg.data)
                        except ValueError:
                            value=msg.data
                        logs.write(json.dumps(dict(bag_s=elapsed,receipt_ns=t,topic=n,data=value),ensure_ascii=False)+'\n')
            except (OSError,MemoryError):
                raise
            except Exception as exc:
                errors[n+' '+type(exc).__name__+': '+str(exc)[:120]]+=1
            tw.writerow([elapsed,t,n,typ,stamp,len(raw)])
        names=set(cfg.get('extra',[]))|{v for v in roles.values() if v}
        missing=sorted(names-set(counts))
        required_missing=[k for k in cfg['required'] if not counts.get(roles.get(k))]
        summary={'run':run.name,'lidar_front_deg':cfg.get('lidar_front_deg',0),'front_half_deg':half,'bag_origin_ns':origin,'bag_duration_s':round(duration,6),
                 'window_bag_s':[round((start-origin)/1e9,6),duration if stop is None else min(duration,center+after)],
                 'roi':list(roi),'decoded_frames':frame_count,
                 'missing_in_window':missing,'required_missing':required_missing,
                 'decode_errors':dict(errors),'zero_or_negative_headers':dict(badstamp),
                 'receipt':{k:stats(v) for k,v in counts.items()},
                 'header':{k:stats(v) for k,v in headers.items()}}
        warn=bool(errors or required_missing or (cam and not frame_count) or not counts)
        summary['needs_review']=warn or bool(missing or badstamp or any(x.get('backwards') or x.get('gaps_over_1_8x_median') or x.get('repeated') for x in summary['header'].values()))
        save(out/'summary.json',summary)
        for name in ('profile.json','run.json'):
            if (run/name).exists():
                shutil.copyfile(run/name,out/name)
        return summary,warn

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--at',type=float,help='event seconds relative to bag start; enables file export')
    p.add_argument('--before',type=float,default=5)
    p.add_argument('--after',type=float,default=3)
    p.add_argument('--every',type=int,default=1,help='save every Nth image')
    p.add_argument('--roi',type=float,nargs=4,default=(0,.5,1,1))
    p.add_argument('--distro',default='humble')
    a=p.parse_args()
    report,bad=analyze(a.run,a.out,a.at,a.before,a.after,a.roi,a.distro,a.every)
    print(json.dumps(report,ensure_ascii=False,indent=2))
    return 2 if bad else 0

if __name__=='__main__':
    sys.exit(main())
