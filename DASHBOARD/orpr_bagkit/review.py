"""Build offline review from a run. No ROS playback."""
import base64, io, json, math, argparse, csv, shutil, sys
from pathlib import Path
from PIL import Image
import numpy as np
from inspect_run import analyze
from field import save
from finals import parse_status
HERE=Path(__file__).resolve().parent

def rows(p):
    with p.open(encoding='utf8',newline='') as f:
        yield from csv.DictReader(f)

def pack(run,out,at=None,before=5,after=3,distro='humble',roi=(0,.5,1,1),clip_roles=()):
    report,bad=analyze(run,out,at,before,after,roi,distro)
    cfg=json.loads((run/'profile.json').read_text(encoding='utf8'))
    meta=json.loads((run/'run.json').read_text(encoding='utf8')) if (run/'run.json').exists() else {}
    data={'title':run.name,'report':report,'meta':meta,'frames':[],'traces':[],'scans':[],'events':[]}
    data.update(sampled=at is None,run_id=run.name,roles=cfg['roles'],event_s=at,distro=distro)
    if at is not None:data['window_s']=report['window_bag_s']
    if at is not None and clip_roles:
        from clip_bag import clip
        names={cfg['roles'].get(k) for k in clip_roles}-{None}
        count=clip(run,out/'selected',*report['window_bag_s'],names,distro)
        report['selected_mcap']={'topics':sorted(names),'messages':count}
    data['commands']=[]
    data['power']=[]
    health={}
    for name in ('settings.json','settings.yaml'):
        path=run/name
        if path.is_file() and path.stat().st_size<=200000:
            raw=path.read_text(encoding='utf8',errors='replace')
            try:meta['parameters']=json.loads(raw)
            except ValueError:meta['parameters']=raw
            break
    for x in rows(out/'frames.csv'):
        data['frames'].append([float(x['bag_s']),float(x['roi_y_ge250_pct']),float(x['roi_y_mean']),x['header_ns'],None])
    # Look up saved originals for a short window, or make sparse, bounded previews of long bags.
    def thumb(im):
        im.thumbnail((576,324))
        f=io.BytesIO()
        im.save(f,format='JPEG',quality=78)
        return 'data:image/jpeg;base64,'+base64.b64encode(f.getvalue()).decode('ascii')
    stride=max(1,math.ceil(len(data['frames'])/450))
    data['stride']=stride
    if at is not None:
        for i,x in enumerate(rows(out/'frames.csv')):
            if x['file'] and i%stride==0:
                with Image.open(out/x['file']) as img:
                    data['frames'][i][4]=thumb(img)
    elif data['frames']:
        from rosbags.rosbag2 import Reader
        from rosbags.typesys import get_typestore,Stores
        from inspect_run import image_of
        targets={int(x['receipt_ns']):i for i,x in enumerate(rows(out/'frames.csv')) if i%stride==0}
        store=get_typestore(Stores('ros2_'+distro.lower()))
        with Reader(run/'bag') as reader:
            for c,t,raw in reader.messages(connections=[c for c in reader.connections if c.topic==cfg['roles']['camera']]):
                if t in targets:
                    data['frames'][targets[t]][4]=thumb(image_of(store.deserialize_cdr(raw,c.msgtype),c.msgtype))
    data['camera']=cfg['roles'].get('camera')
    data['scan_topic']=cfg['roles'].get('scan')
    with (out/'lidar.jsonl').open(encoding='utf8') as f:
        for x,pts in zip(rows(out/'scans.csv'),f,strict=True):
            data['scans'].append([float(x['bag_s']),float(x['min_valid_m']) if x['min_valid_m'] else None,
                                 json.loads(pts),x['header_ns'],x['frame_id']])
    data['system']=[]
    if (run/'system.csv').exists():
        for row in rows(run/'system.csv'):
            try:
                t=(int(row['wall_ns'])-report['bag_origin_ns'])/1e9
                if report['window_bag_s'][0]<=t<=report['window_bag_s'][1]:
                    data['system'].append([t,round(int(row['available_ram_kib'])/2**20,3) if row['available_ram_kib'] else None,
                                          round(int(row['free_bytes'])/2**30,3),float(row['load1'])])
            except (KeyError,ValueError,TypeError):continue
    data['system'].sort(key=lambda v:v[0])
    statuses=[]
    data['vehicle']=cfg.get('vehicle')
    for line in (out/'debug.jsonl').read_text(encoding='utf8').splitlines():
        x=json.loads(line)
        d=x['data']
        if x['topic']==cfg['roles'].get('finals_status'):
            try:status=parse_status(str(d))
            except ValueError:
                data['events'].append([x['bag_s'],'본선 상태 해석 실패','점검',None,d])
                continue
            if not statuses or statuses[-1][1]['state']!=status['state']:
                kind='점검' if status['state'] in ('waiting_camera','waiting_lidar','error') else '상태 전환'
                data['events'].append([x['bag_s'],status['reason'] or status['state'],kind])
            statuses.append([x['bag_s'],status])
        elif x['topic']==cfg['roles'].get('trace') and isinstance(d,dict):
            data['traces'].append([x['bag_s'],d])
        elif x['topic']==cfg['roles'].get('rosout') and isinstance(d,dict) and isinstance(d.get('level'),int):
            level='FATAL' if d['level']>=50 else 'ERROR' if d['level']>=40 else 'WARN' if d['level']>=30 else 'INFO'
            dest=data.setdefault('info_logs',[]) if level=='INFO' else data['events']
            dest.append([x['bag_s'],str(d.get('node',''))+' · '+str(d.get('message','')),'ROS '+level,None,d])
        elif x['topic']==cfg['roles'].get('battery') and isinstance(d,dict):
            data['power'].append([x['bag_s'],d])
            level=(d.get('present'),d.get('health'))
            if level!=health.get('battery') and (level[0] is False or (level[1] or 0)>1):
                data['events'].append([x['bag_s'],'배터리 상태 확인 · 장착 또는 진단 경고','점검',None,d])
            health['battery']=level
        elif x['topic']==cfg['roles'].get('diagnostics') and isinstance(d,list):
            for row in d:
                if not isinstance(row,dict):continue
                name=str(row.get('name',''))
                if row.get('level') in (1,2,3) and health.get(name)!=row['level']:
                    data['events'].append([x['bag_s'],name+' · '+str(row.get('message','')),'점검',None,row])
                health[name]=row.get('level')
        elif x['topic'] in [cfg['roles'].get(k) for k in ('cmd_requested','cmd_sent','feedback','camera_status','diagnostics')]:
            data['commands'].append([x['bag_s'],x['topic'],d])
        elif x['topic']==cfg['roles'].get('event'):
            data['events'].append([x['bag_s'],str(d),'차량'])
    if not data['traces']:data['traces']=statuses
    else:data['finals_status']=statuses
    if cfg.get('vehicle')=='hanyang_finals':
        data.setdefault('warnings',[]).append('본선 차량 · 정면 180° 적용 · /motor는 ROS 발행값입니다. 실제 모터 동작은 미확인입니다.')
    marks=run/'marks.jsonl'
    if marks.exists():
        shutil.copyfile(marks,out/marks.name)
        prior=-1
        for line in marks.read_text(encoding='utf8').splitlines():
            try:m=json.loads(line)
            except ValueError:
                data.setdefault('warnings',[]).append('일부 현장 표식 해석 실패')
                continue
            t=(m['wall_ns']-report['bag_origin_ns'])/1e9
            if report['window_bag_s'][0]<=t<=report['window_bag_s'][1]:
                data['events'].append([t,m['text'],'현장 · PC 시각 근사',m.get('mission'),m])
            elif 0<=t<=report['bag_duration_s']:
                if t<report['window_bag_s'][0] and t>prior and m.get('mission'):
                    data['mission_before_window']=m['mission']
                    prior=t
            else:
                data.setdefault('warnings',[]).append('기록 밖의 현장 메모는 marks.jsonl 확인. PC와 bag 시각을 대조하세요.')
    log=run.parent/('record_'+run.name+'.log')
    if log.is_file():shutil.copyfile(log,out/'record.log')
    for n in ('settings.yaml','settings.json','publishers.json','topics.json','qos.yaml','system.csv','record.log'):
        if (run/n).is_file():
            shutil.copyfile(run/n,out/n)
    if data['frames']:
        peak=max(data['frames'],key=lambda x:x[1])
        data['events'].append([peak[0],f'밝은 픽셀 비율 최고 {peak[1]:.1f}%','관측'])
        gaps=[(b[0]-a[0],b[0]) for a,b in zip(data['frames'],data['frames'][1:])]
        if gaps:
            dt,loc=max(gaps)
            data['events'].append([loc,f'영상 수신 간격 최대 {dt*1000:.0f} ms','관측'])
    if data['scans']:
        empty=False
        for sc in data['scans']:
            if sc[1] is None and not empty:data['events'].append([sc[0],'라이다 유효 거리 없음','점검'])
            empty=sc[1] is None
        gaps=[(b[0]-a[0],b[0]) for a,b in zip(data['scans'],data['scans'][1:])]
        if gaps:
            gap,t=max(gaps)
            data['events'].append([t,f'스캔 수신 간격 최대 {gap*1000:.0f} ms','관측'])
    for point in data['traces']:
        if isinstance(point[1].get('transition'),str) and point[1]['transition']:
            data['events'].append([point[0],point[1]['transition'],'상태 전환'])
    # OT restrictions apply to the team's Arduino command units only.
    anomalies={}
    def flag(label,t):
        anomalies.setdefault(label,[]).append(t)
    prev=None
    for t,v in data['traces']:
        num=lambda x:isinstance(x,(float,int)) and not isinstance(x,bool) and math.isfinite(x)
        if num(v.get('seq')) and prev and num(prev.get('seq')) and v['seq']!=prev['seq']+1:
            flag('판단 순번 불연속',t)
        if v.get('center_crossed') is True and v.get('lap')==1 and v.get('mission')=='lane' and not (prev or {}).get('center_crossed'):
            flag('1랩 중앙선 침범 판단 · 영상 확인',t)
        if num(v.get('zone_end_s')) and num(v.get('zone_start_s')) and not num((prev or {}).get('zone_end_s')):
            span=v['zone_end_s']-v['zone_start_s']
            if 0<=span<20:flag(f'구간 추정 {span:.2f}초 · 20초 미만',t)
        if v.get('send_ok') is False:flag('명령 전송 실패',t)
        if v.get('lane_detected') is False and (prev or {}).get('lane_detected') is not False:flag('차선 미검출 시작',t)
        if v.get('units')=='arduino' and v.get('send_ok') is True:
            u,s=v.get('steer_sent'),v.get('speed_sent')
            if num(u) and not 45<=u<=135:flag('전송 조향 범위 밖',t)
            if num(s) and not 90<=s<=119:flag('전송 속도 범위 밖',t)
            if prev and prev.get('units')=='arduino' and prev.get('send_ok') is True and num(v.get('cmd_seq')) and num(prev.get('cmd_seq')) and v['cmd_seq']==prev['cmd_seq']+1 and num(u) and num(prev.get('steer_sent')) and abs(u-prev['steer_sent'])>15:
                flag('연속 전송 조향 차이 15 초과',t)
        prev=v
    for k,seq in anomalies.items():
        data['events'].append([seq[0],f'{k} · {len(seq)}건 중 첫 시점','점검'])
    for name,items in [('영상',data['frames']),('스캔',data['scans'])]:
        if len(items)<3:continue
        intervals=[b[0]-a[0] for a,b in zip(items,items[1:])]
        limit=float(np.median(intervals))*1.8
        for delta,row in zip(intervals,items[1:]):
            if limit>0 and delta>limit and not any(e[0]==row[0] and '간격 최대' in e[1] for e in data['events']):
                data['events'].append([row[0],f'{name} 수신 간격 증가 · {delta*1000:.1f} ms','수신 간격'])
    if anomalies or any(e[2]=='점검' or e[2] in ('ROS WARN','ROS ERROR','ROS FATAL') for e in data['events']):report['needs_review']=True
    report['trace_flags_s']=anomalies
    save(out/'summary.json',report)
    data['events'].sort(key=lambda v:v[0])
    # Keep nanosecond stamps lossless for JavaScript. Do not execute strings from the bag.
    def clean(x):
        if isinstance(x,dict): return {k:clean(v) for k,v in x.items()}
        if isinstance(x,list): return [clean(v) for v in x]
        if isinstance(x,int) and abs(x)>2**53-1: return str(x)
        if isinstance(x,float) and not math.isfinite(x): return None
        return x
    text=json.dumps(clean(data),ensure_ascii=False,separators=(',',':')).replace('<','\\u003c')
    (out/'review.html').write_text((HERE/'viewer.html').read_text(encoding='utf8').replace('id="record" type="application/json">null<','id="record" type="application/json">'+text+'<',1),encoding='utf8')
    print('검토 필요' if report['needs_review'] else '완료',out/'review.html')

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('run',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--at',type=float)
    p.add_argument('--before',type=float,default=5)
    p.add_argument('--after',type=float,default=3)
    p.add_argument('--clip-roles',nargs='*',default=[])
    p.add_argument('--distro',default='humble')
    p.add_argument('--roi',type=float,nargs=4,default=(0,.5,1,1))
    pack(**vars(p.parse_args()))
