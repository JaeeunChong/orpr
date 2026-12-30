"""Local-only dashboard. stdlib on the vehicle; optional offline analysis environment."""
import datetime as dt
import json,os,sys,signal,subprocess,time,shutil,threading,secrets,re,webbrowser
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from recording import Growth, check_run, backup_files, write_backup
from finals import configure, EXPECTED
from field import live,suggest,selected,save,ROLES,AUTO,NAMES

HERE=Path(__file__).resolve().parent
ROOT=Path(os.environ.get('ORPR_DATA',Path.home()/'HY-RIDER-runs')).expanduser().resolve()
ROOT.mkdir(parents=True,exist_ok=True)
PY=Path(sys.executable)
VENV=HERE/'.analysis'
AP=VENV/('Scripts/python.exe' if os.name=='nt' else 'bin/python')
if os.getenv('ORPR_PYTHON'):AP=Path(os.environ['ORPR_PYTHON'])
lock=threading.RLock()
proc=watch=job=None
last_run=None
growth=finished=record_config=None
transferring=False
started=0
topics={}
watch_config=None
REMOTE=os.getenv('ORPR_JETSON')=='1'
latest={}
job_name=''
job_out=None
stopping=False
joblog=ROOT/'analysis.log'
def runs():
    return sorted([d.name for d in ROOT.iterdir() if valid(d.name) and d.is_dir() and not d.is_symlink() and (d/'bag/metadata.yaml').exists() and (d/'profile.json').is_file()],reverse=True)
def valid(s):
    return isinstance(s,str) and re.fullmatch(r'[A-Za-z0-9_-]{1,75}',s)
def run_path(n):
    if not valid(n) or (ROOT/n).is_symlink(): raise ValueError('영문, 숫자, 밑줄, 하이픈으로 주행 이름을 지정하세요.')
    return ROOT/n
def active(p):return p is not None and p.poll() is None
def tail(p):
    if not p or not p.is_file():return ''
    with p.open('rb') as f:
        f.seek(max(p.stat().st_size-1500,0));return f.read().decode('utf8','replace')
def stream(p):
    for line in p.stdout:
        try:
            item=json.loads(line)
            if p is watch:latest[item['role']]=dict(item,seen=time.time())
        except (ValueError,KeyError):pass
def monitor(p,d):
    while active(p):
        try:
            with (d/'system.csv').open('a') as f:
                if f.tell()==0:f.write('wall_ns,free_bytes,load1,available_ram_kib,max_thermal_zone_raw\n')
                ram=re.search(r'MemAvailable:\s+(\d+)',Path('/proc/meminfo').read_text(encoding='utf8'))
                temp=[]
                for z in Path('/sys/class/thermal').glob('thermal_zone*/temp'):
                    try:temp.append(int(z.read_text(encoding='utf8')))
                    except (ValueError,OSError):pass
                f.write(f'{time.time_ns()},{shutil.disk_usage(ROOT).free},{os.getloadavg()[0]},{ram.group(1) if ram else ""},{max(temp,default="")}\n')
        except Exception: pass
        time.sleep(2)
def newjob(cmd,name):
    global job,job_name
    with joblog.open('w') as log:
        job=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
    job_name=name
mark_lock=threading.Lock()
catalog_time=0
catalog={}
def load_json(path):
    try:return json.loads(path.read_text(encoding='utf8'))
    except (OSError,ValueError):return {}
def library():
    global catalog_time,catalog
    if time.monotonic()-catalog_time<4 and catalog:return catalog
    reviews=[]
    for f in ROOT.glob('*/review_*/review.html'):
        if f.resolve().is_relative_to(ROOT) and valid(f.parent.name) and valid(f.parent.parent.name):
            reviews.append(f)
    reviews.sort(key=lambda f:f.stat().st_mtime,reverse=True)
    names=sorted(runs(),key=lambda n:(ROOT/n/'bag/metadata.yaml').stat().st_mtime,reverse=True)
    info={}
    for n in names:
        d=ROOT/n
        m=load_json(d/'run.json')
        recent=next((f for f in reviews if f.parent.parent==d),None)
        report=load_json(recent.parent/'summary.json') if recent else {}
        marks=(d/'marks.jsonl')
        labels=[]
        if marks.is_file():
            for line in marks.read_text(encoding='utf8',errors='replace').splitlines():
                try:
                    item=json.loads(line)
                    labels.append(str(item.get('text',''))+' '+str(item.get('mission') or ''))
                except (ValueError,AttributeError):continue
        info[n]=dict(date=dt.datetime.fromtimestamp((d/'bag/metadata.yaml').stat().st_mtime).strftime('%Y-%m-%d %H:%M'),
          vehicle=m.get('vehicle_id'),duration=report.get('bag_duration_s'),marks=labels,observed=m.get('observed'),
          favorite=bool(m.get('favorite')),quality=('점검 필요' if report.get('needs_review') else '분석 완료') if report else '분석 전')
    catalog=dict(runs=names,info=info,reviews=[f.relative_to(ROOT).as_posix() for f in reviews])
    catalog_time=time.monotonic()
    return catalog

def mark(q,received):
    # Keep mark acknowledgements independent from ROS discovery and analysis.
    with mark_lock:
        d=run_path(q['run'])
        uid=q['id']
        if not valid(uid) or not d.is_dir():raise ValueError('표식과 주행 ID 확인')
        path=d/'marks.jsonl'
        if path.exists():
            for row in path.read_text(encoding='utf8').splitlines():
                try:old=json.loads(row)
                except ValueError:continue
                if old.get('id')==uid:return old
        if not ((d==last_run and active(proc)) or
                ((d/'bag/metadata.yaml').is_file() and (d/'profile.json').is_file()
                 and (d/'run.json').is_file() and load_json(d/'run.json').get('run')==d.name)):
            raise ValueError('원래 주행에 다시 연결하세요. 표식 초안은 유지됩니다.')
        click=int(q['click_ms'])*1000000
        offset=q.get('clock_offset_ms')
        if REMOTE:
            click=click+int(offset*1e6) if isinstance(offset,(int,float)) else received
        row=dict(id=uid,run=d.name,text=str(q['text'])[:300],mission=q.get('mission'),
          click_ms=q['click_ms'],wall_ns=click,received_ns=str(received),saved_ns=str(time.time_ns()),
          elapsed_s=q.get('elapsed'),sensors=q.get('sensors'),power=q.get('power'),frame_ns=q.get('frame_ns'),frame_seen=q.get('frame_seen'),clock_offset_ms=offset,clock_rtt_ms=q.get('clock_rtt_ms'),
          clock=('estimated Jetson wall' if offset is not None else 'server receipt') if REMOTE else 'approximate browser wall')
        with path.open('a',encoding='utf8') as f:
            f.write(json.dumps(row,ensure_ascii=False)+'\n')
            f.flush()
            os.fsync(f.fileno())
        return row
def state():
    global finished, catalog_time
    running=active(proc)
    d=last_run
    free=shutil.disk_usage(ROOT).free
    size=0
    health={}
    status='대기'
    if running:
        for f in (d/'bag').glob('*'):
            try:
                if f.is_file():size+=f.stat().st_size
            except FileNotFoundError:pass  # SQLite can remove its journal during a poll.
        health=growth.sample(time.monotonic(),size,free)
        if record_config and active(watch) and time.monotonic()-started>5:
            for role,label in [('camera','카메라'),('scan','LiDAR')]:
                if not record_config['profile']['roles'].get(role):continue
                sample=latest.get(role,{})
                if time.time()-sample.get('seen',0)>2 or sample.get('error'):
                    health['alerts'].append(label+' 미리보기 수신 점검')
        status=('종료 처리 중' if stopping else '파일 생성 대기' if not size else
                '기록 점검 필요' if health['alerts'] else '파일 증가 확인' if health['growing'] else '파일 생성 · 확인 중')
    elif d:
        if finished is None:
            finished=check_run(d)
            finished['elapsed']=round(time.monotonic()-started)
            if not stopping or proc.returncode not in (0,130,-signal.SIGINT):
                finished['level']='warn'
                finished['issues'].append('예상치 못한 종료 · 로그 확인')
            catalog_time=0
        size=finished['size']
        status='파일·건수 확인' if finished['level']=='ok' else '저장 점검 필요'
    # Retain compact evidence for marks from a non-preview tab without streaming images.
    snapshot={}
    if running and active(watch):
        for k,v in latest.copy().items():
            if k in ('_graph','rosout'):continue
            snapshot[k]={key:val for key,val in v.items()
                         if key in ('seen','hz','error','header_ns','power','state','reason',
                                    'steer_limited','speed_limited','steer_ros','speed_ros','mission','preview')}
    return dict(root=str(ROOT),jetson=REMOTE,watch_config=watch_config if active(watch) else None,ros=os.getenv('ROS_DISTRO') if shutil.which('ros2') else None,now=time.time(),active=running,watch=active(watch),
        health=health,finished=finished,stopping=running and stopping,transferring=transferring,
        status=status,elapsed=round(time.monotonic()-started) if running else (finished or {}).get('elapsed',0),name=d.name if d else None,bytes=size,
        free=round(free/2**30,2),latest={},snapshot=snapshot,record_config=record_config if running else None,log=tail(ROOT/('record_'+d.name+'.log')) if d else '',
        **library(),result=job_out,analysis=AP.exists(),busy=active(job),task=job_name,
        jobstatus=('작업 중' if active(job) else '완료' if job.returncode==0 else '실패') if job else '',joblog=tail(joblog) if job else '')
def api(q):
    global growth,finished,record_config,watch_config,topics,proc,started,last_run,watch,latest,job_out,stopping
    a=q.get('action')
    global catalog_time
    if a=='status':
        if job_out and not active(job) and job_out not in catalog.get('reviews',[]) and job.returncode==0:
            catalog_time=0
        return state()
    if a=='check':
        d=run_path(q['run'])
        if d==last_run and active(proc):raise ValueError('녹화 종료 후 확인하세요.')
        if d.name not in runs():raise ValueError('주행 폴더 확인')
        return check_run(d)
    if a=='preset':
        path=ROOT/'topic_preset.json'
        if 'preset' in q:save(path,q['preset'])
        return load_json(path)
    if a=='notes':
        d=run_path(q['run'])
        if not (d/'profile.json').is_file():raise ValueError('주행을 찾지 못했습니다.')
        path=d/'review_notes.json'
        if 'notes' in q:
            notes=q['notes']
            if not isinstance(notes,list) or not all(isinstance(e,list) and len(e)>=4 and isinstance(e[0],(int,float)) and isinstance(e[1],str) and e[2]=='메모' for e in notes):raise ValueError('메모 형식 확인')
            tmp=d/'.review_notes.tmp'
            save(tmp,notes)
            tmp.replace(path)
        return dict(notes=json.loads(path.read_text(encoding='utf8')) if path.exists() else None)
    catalog_time=0
    if a in ('candidates','sources','link'):
        if active(proc) or active(job):raise ValueError('진행 중인 작업을 먼저 마치세요.')
        if not AP.exists():raise ValueError('먼저 분석 도구를 설치하세요.')
        names=[d.name for d in ROOT.iterdir() if valid(d.name) and d.is_dir() and not d.is_symlink()
               and (d/'bag/metadata.yaml').is_file() and not (d/'profile.json').exists()]
        if a=='candidates':return {'names':names}
        if q['run'] not in names:raise ValueError('새 bag 폴더를 선택하세요.')
        d=run_path(q['run'])
        text=subprocess.check_output([AP,HERE/'list_topics.py',d/'bag'],text=True,timeout=30)
        ts=json.loads(text)
        if a=='sources':return {k:[n for n,t in ts.items() if t in AUTO[k]] for k in ('camera','scan')}
        cfg=suggest(ts);cfg['roles'].update(camera=q['camera'] or None,scan=q['scan'] or None)
        cfg['required']=[k for k in ('camera','scan') if cfg['roles'][k]]
        selected(cfg,ts)
        save(d/'profile.json',cfg)
        if not (d/'topics.json').exists():save(d/'topics.json',ts)
        return {'linked':True}
    if a=='probe':
        if not shutil.which('ros2'):raise ValueError('ROS 2 CLI를 찾지 못했습니다. ROS 환경이 있는 차량에서 조회하세요.')
        topics=live()
        if not topics:raise ValueError('토픽이 없습니다. 센서 노드와 ROS 환경을 확인하세요.')
        return dict(topics=topics,profile=configure(suggest(topics),topics,q.get('finals',False)))
    if a=='watchoff':
        if active(watch):watch.terminate()
        latest={}
    elif a in ('watch','record'):
        if not topics:raise ValueError('먼저 토픽을 조회하세요.')
        cfg=suggest(topics)
        if q.get('finals'):
            configure(cfg,topics,True)
        else:
            for key in ('vehicle','lidar_front_deg','front_half_deg'):cfg.pop(key,None)
        cfg['roles']={k:q['roles'].get(k) or None for k in ROLES}
        if cfg.get('vehicle')=='hanyang_finals':
            for k,(_,typ) in EXPECTED.items():
                name=cfg['roles'].get(k)
                if name and topics.get(name)!=typ:raise ValueError(f'{name} 메시지 형식 확인')
        cfg['extra']=q.get('extra',[])
        cfg['storage']=q.get('storage','sqlite3')
        cfg['required']=[k for k in ('camera','scan') if cfg['roles'][k]]
        if a=='watch':
            # Health monitoring can be used even before a camera or scanner is available.
            cfg['required']=[k for k,n in cfg['roles'].items() if n]
        selected(cfg,topics)
        if a=='watch':
            if active(watch):raise ValueError('미리보기가 이미 실행 중입니다.')
            if active(proc) and record_config and cfg['roles']!=record_config['profile']['roles']:
                raise ValueError('녹화 중에는 현재 주행과 같은 토픽으로 확인하세요.')
            pairs={k:[n,topics[n]] for k,n in cfg['roles'].items() if n}
            for n in cfg['extra']:
                if n not in cfg['roles'].values():pairs['extra:'+n]=[n,topics[n]]
            latest={}
            with (ROOT/'preview.log').open('w') as log:
                watch=subprocess.Popen([PY,HERE/'preview.py',json.dumps(pairs),str(cfg.get('lidar_front_deg',0))],stdout=subprocess.PIPE,stderr=log,text=True)
            watch_config=dict(profile=cfg,topics=topics)
            threading.Thread(target=stream,args=(watch,),daemon=True).start()
        else:
            if active(proc) or active(job):raise ValueError('기존 작업을 먼저 마치세요.')
            if active(watch) and watch_config and cfg['roles']!=watch_config['profile']['roles']:
                raise ValueError('미리보기와 녹화 토픽이 다릅니다. 미리보기를 끄고 다시 선택하세요.')
            if transferring:raise ValueError('백업 전송 중입니다. 완료 또는 취소 후 시작하세요.')
            if shutil.disk_usage(ROOT).free<5*2**30:raise ValueError('여유 공간 5 GiB 미만')
            d=run_path(q['name'])
            if d.exists():raise ValueError('이미 있는 주행 이름입니다.')
            profile=ROOT/('.profile_'+secrets.token_hex(5)+'.json')
            save(profile,cfg)
            with (ROOT/('record_'+d.name+'.log')).open('w') as log:
                proc=subprocess.Popen([PY,'-u',HERE/'field.py','record',d,'--config',profile],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            record_config=dict(profile=cfg,topics=topics)
            started=time.monotonic();last_run=d;stopping=False;finished=None;growth=Growth(started)
            threading.Thread(target=monitor,args=(proc,d),daemon=True).start()
    elif a=='stop':
        if active(proc) and not stopping:
            if q.get('run')!=last_run.name:raise ValueError('녹화 대상이 바뀌었습니다. 주행 이름을 다시 확인하세요.')
            proc.send_signal(signal.SIGINT);stopping=True
    elif a in ('install','build','demo'):
        if active(job) or active(proc):raise ValueError('분석 또는 녹화가 끝난 뒤 시도하세요.')
        job_out=None
        if a=='install':
            newjob([PY,HERE/'setup_local.py'],'분석 도구 설치')
        else:
            if not AP.exists():raise ValueError('분석 도구를 먼저 설치하세요.')
            if a=='demo':
                newjob([AP,HERE/'test_kit.py','--demo',ROOT/('sample_'+str(int(time.time())))],'합성 bag 생성')
            else:
                d=run_path(q['run'])
                if d.name not in runs():raise ValueError('주행을 선택하세요.')
                out=d/('review_'+dt.datetime.now().strftime('%m%d_%H%M%S_%f'))
                cmd=[AP,HERE/'review.py',d,out,'--distro',q['distro'],'--roi',*map(str,q['roi'])]
                if q.get('at') not in (None,''):
                    before,after=float(q.get('before',5)),float(q.get('after',3))
                    if not (0<=before and 0<=after and 0<before+after<float('inf')):raise ValueError('분석 구간 확인')
                    cmd+=['--at',str(float(q['at'])),'--before',str(before),'--after',str(after)]
                if q.get('clip_roles'):
                    if q.get('at') in (None,'') or not set(q['clip_roles'])<=set(ROLES):
                        raise ValueError('구간 및 토픽 역할 확인')
                    cmd+=['--clip-roles',*q['clip_roles']]
                job_out=(out/'review.html').relative_to(ROOT).as_posix()
                newjob(cmd,'주행 분석')
    elif a=='meta':
        d=run_path(q['run'])
        if d.name not in runs():raise ValueError('주행을 선택하세요.')
        path=d/'run.json'
        meta=json.loads(path.read_text(encoding='utf8')) if path.is_file() else {}
        if 'fields' in q:
            for k in ('venue','vehicle_id','battery_start','lighting','camera_exposure_gain_wb','layout','expected','observed','notes'):
                if k in q['fields']:meta[k]=str(q['fields'][k])[:1000]
            if 'favorite' in q['fields']:meta['favorite']=bool(q['fields']['favorite'])
            if 'official_time_s' in q['fields']:
                val=q['fields']['official_time_s']
                if val is not None and str(val).strip():
                    val=float(val)
                    if not 0<val<86400:raise ValueError('공식 IR 구간 기록을 초 단위로 입력하세요.')
                    meta['official_time_s']=val
                else:meta['official_time_s']=None
            save(path,meta)
        return meta
    elif a=='folder':
        if sys.platform=='win32':os.startfile(ROOT)
        else:subprocess.Popen(['open' if sys.platform=='darwin' else 'xdg-open',ROOT])
    elif a=='exit':
        if transferring:raise ValueError('백업 전송이 끝난 뒤 종료하세요.')
        if active(proc) or active(job):raise ValueError('녹화나 분석을 먼저 마치세요.')
        if active(watch):watch.terminate()
        threading.Thread(target=server.shutdown,daemon=True).start()
        return {'exit':True}
    else:raise ValueError('알 수 없는 요청')
    return state()

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def reply(self,b,typ='application/json',status=200):
        self.send_response(status);self.send_header('Content-Type',typ+'; charset=utf-8')
        self.send_header('Cache-Control','no-store');self.send_header('Referrer-Policy','no-referrer')
        self.send_header('X-Frame-Options','SAMEORIGIN');self.send_header('Content-Length',str(len(b)))
        self.end_headers();self.wfile.write(b)
    def download(self, name):
        global transferring
        with lock:
            if transferring or active(proc):return self.send_error(409)
            if name not in runs():return self.send_error(404)
            d=run_path(name)
            files=backup_files(d)
            if d/'bag/metadata.yaml' not in files:return self.send_error(404)
            transferring=True
        try:
            self.send_response(200)
            self.send_header('Content-Type','application/zip')
            self.send_header('Content-Disposition',f'attachment; filename="{name}.zip"')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            write_backup(self.wfile,d,files)
        except (BrokenPipeError,ConnectionResetError):pass
        finally:
            with lock:transferring=False
    def do_GET(self):
        if self.headers.get('Host')!=host or not self.path.startswith(base):return self.send_error(404)
        key=self.path[len(base):]
        if re.fullmatch(r'backup/[A-Za-z0-9_-]{1,75}',key):
            return self.download(key.split('/')[1])
        if key in ('','viewer.html','debug.html'):
            path=HERE/(key or 'panel.html')
        elif re.fullmatch(r'[A-Za-z0-9_-]+/review_[A-Za-z0-9_-]+/review.html',key) and (ROOT/key).resolve().is_relative_to(ROOT):
            path=ROOT/key
        else:return self.send_error(404)
        if not path.is_file():return self.send_error(404)
        content=path.read_bytes()
        # Render old results through the local viewer. Only import escaped JSON.
        if key.endswith('/review.html'):
            prefix=b'<script id="record" type="application/json">'
            if prefix in content:
                record=json.loads(content.split(prefix,1)[1].split(b'</script>',1)[0])
                data=json.dumps(record,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<','\\u003c').encode()
                content=(HERE/'viewer.html').read_bytes().replace(prefix+b'null<',prefix+data+b'<',1)
            else:return self.send_error(422)
        self.reply(content,'text/html')
    def do_POST(self):
        if self.headers.get('Host')!=host or self.path!=base+'api' or self.headers.get('Origin')!='http://'+host or self.headers.get('Content-Type')!='application/json':
            return self.send_error(403)
        try:
            n=int(self.headers['Content-Length'])
            if not 0<n<100000:raise ValueError('요청 크기 확인')
            q=json.loads(self.rfile.read(n))
            if q.get('action')=='mark':
                data=mark(q,time.time_ns())
            elif q.get('action')=='preview':
                data=dict(watch=active(watch),now=time.time(),latest=dict(latest),finals=bool(watch_config and watch_config['profile'].get('vehicle')=='hanyang_finals'))
            else:
                with lock:
                    data=api(q)
                    if 'status' in data and watch and not active(watch):data['previewerr']=tail(ROOT/'preview.log')
        except Exception as e:
            data={'error':str(e)}
        self.reply(json.dumps(data,ensure_ascii=False).encode())

if __name__=='__main__':
    server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
    host='127.0.0.1:'+str(server.server_port)
    base='/'+secrets.token_urlsafe(22)+'/'
    url='http://'+host+base
    if REMOTE:
        info=Path(os.environ['ORPR_SESSION'])
        info.write_text(json.dumps(dict(url=url,pid=os.getpid())),encoding='utf8')
    print(url,flush=True)
    if not os.getenv('ORPR_HEADLESS'):webbrowser.open(url)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        if active(proc) and not stopping:proc.send_signal(signal.SIGINT)
        if active(watch):watch.terminate()
        if active(proc):proc.wait()
