"""ROS 2 topic discovery and explicit recording. Never publishes or replays."""
import argparse
from finals import configure
import datetime
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

CAMERA = {'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'}
AUTO = {'camera': CAMERA, 'battery': {'sensor_msgs/msg/BatteryState'}, 'scan': {'sensor_msgs/msg/LaserScan'},
        'camera_info': {'sensor_msgs/msg/CameraInfo'}, 'imu': {'sensor_msgs/msg/Imu'},
        'odom': {'nav_msgs/msg/Odometry'}}
NAMES = {'tf_static': '/tf_static', 'tf': '/tf', 'trace': '/orpr/trace',
         'event': '/orpr/event', 'diagnostics': '/diagnostics', 'rosout':'/rosout'}
ROLES = ['finals_status','camera','camera_info','scan','tf_static','tf','trace','event','odom','imu','battery',
         'diagnostics','cmd_requested','cmd_sent','feedback','camera_status','start_signal','rosout']

def output(*args):
    return subprocess.run(args, capture_output=True, text=True, check=True, timeout=30).stdout

def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n',encoding='utf8')

def live():
    raw = output('ros2','topic','list','-t')
    return {a:b.strip() for a,b in re.findall(r'^(\/\S+)\s+\[([^\]]+)\]',raw,re.M)}

def suggest(topics):
    mapped = dict.fromkeys(ROLES)
    for role,types in AUTO.items():
        choices = [k for k,v in topics.items() if v in types]
        if len(choices)==1:
            mapped[role]=choices[0]
    for role,name in NAMES.items():
        if name in topics:
            mapped[role]=name
    return configure({'roles':mapped,'required':['camera'],'extra':[], 'storage':'sqlite3',
            'split_bytes':2000000000,'min_free_gib':5,'qos_file':None,
            'note':'직접 확인 후 roles를 수정합니다. null은 제외, extra는 추가 토픽 목록입니다.'},topics)

def selected(cfg, topics):
    if not cfg['required'] or not all(cfg['roles'].get(k) for k in cfg['required']):
        raise ValueError('필수 역할 매핑이 비어 있습니다. 설정을 검토하세요.')
    names=list(dict.fromkeys([x for x in cfg['roles'].values() if x]+cfg['extra']))
    for n in names:
        if n not in topics or not n.startswith('/'):
            raise ValueError(f'현재 목록에 없는 토픽 {n}. 이름을 수정하거나 선택 항목을 null로 바꾸세요.')
    for role,types in AUTO.items():
        n=cfg['roles'].get(role)
        if n and topics[n] not in types:
            raise ValueError(f'{role} 타입 확인 필요: {topics[n]}')
    return names

def git_info(directory=None):
    cmd=['git','-C',str(directory or Path(__file__).resolve().parent)]
    try:
        return {'commit':output(*cmd,'rev-parse','HEAD').strip(),
                'dirty':bool(output(*cmd,'status','--porcelain').strip())}
    except (OSError, subprocess.SubprocessError):
        return {'commit':None,'dirty':None}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['probe','plan','record'])
    p.add_argument('dest',type=Path)
    p.add_argument('--config',type=Path)
    p.add_argument('--settings',type=Path,help='주행에 실제 사용한 설정 파일 하나 (비밀번호 등 제외)')
    a=p.parse_args()
    if not shutil.which('ros2'):
        raise SystemExit('ROS 2 CLI가 없습니다. 차량의 설치 여부와 setup.bash를 확인하세요. 자동 설치하지 않습니다.')
    topics=live()
    if not topics:
        raise ValueError('토픽이 없습니다. 센서 노드, ROS_DOMAIN_ID, ROS 환경을 확인하세요.')
    if a.action=='probe':
        a.dest.mkdir(parents=True,exist_ok=False)
        save(a.dest/'topics.json',topics)
        save(a.dest/'profile.json',suggest(topics))
        print(json.dumps(topics,indent=2,ensure_ascii=False))
        print('카메라 중복, 실제 센서와 주행 출력 토픽을 확인한 뒤 profile.json을 편집하세요.')
        return
    if not a.config:
        p.error('--config 필요')
    cfg=json.loads(a.config.read_text(encoding='utf8'))
    names=selected(cfg,topics)
    if a.dest.exists():
        raise ValueError('기존 경로는 덮어쓰지 않습니다.')
    storage=cfg['storage']
    if storage not in ('sqlite3','mcap') or int(cfg['split_bytes'])<0:
        raise ValueError('storage 또는 split_bytes 확인')
    cmd=['ros2','bag','record','-o',str(a.dest/'bag'),'-s',storage,'-b',str(int(cfg['split_bytes']))]
    qos=cfg.get('qos_file')
    if qos:
        qos=(a.config.parent/qos).resolve(strict=True)
        cmd+=['--qos-profile-overrides-path',str(qos)]
    cmd+=names
    import shlex
    print(shlex.join(cmd),flush=True)
    if a.action=='plan':
        return
    git=git_info()
    a.dest.parent.mkdir(parents=True,exist_ok=True)
    free=shutil.disk_usage(a.dest.parent).free/2**30
    if free<cfg['min_free_gib']:
        raise ValueError('설정한 여유 공간 미만입니다.')
    if storage=='mcap' and 'mcap' not in output('ros2','bag','record','--help'):
        raise ValueError('MCAP 선택 가능 여부를 확인할 수 없습니다. sqlite3 사용을 검토하세요.')
    a.dest.mkdir()
    save(a.dest/'profile.json',cfg)
    save(a.dest/'topics.json',topics)
    if a.settings:
        shutil.copyfile(a.settings,a.dest/('settings'+a.settings.suffix))
    if qos:
        shutil.copyfile(qos,a.dest/'qos.yaml')
    from concurrent.futures import ThreadPoolExecutor
    def describe(name):
        try:return subprocess.check_output(['ros2','topic','info','-v',name],text=True,timeout=4)
        except (OSError,subprocess.SubprocessError):return 'unavailable'
    print('토픽 연결 정보 확인 중 · 녹화 시작 전',flush=True)
    with ThreadPoolExecutor(max_workers=3) as pool:
        info=dict(zip(names,pool.map(describe,names)))
    save(a.dest/'publishers.json',info)
    manifest={'run':a.dest.name,'git':git,'recorder_git':git,
        'drive_git':git_info(os.environ['ORPR_DRIVE_REPO']) if os.getenv('ORPR_DRIVE_REPO') else None,'ros_distro':os.getenv('ROS_DISTRO'),
        'requested_at':datetime.datetime.now().astimezone().isoformat(),'free_gib':round(free,2),
        'recorded_topics_requested':names,'vehicle_id':None,'venue':None,'battery_start':None,
        'layout':None,'lighting':None,'camera_exposure_gain_wb':None,'camera_mount':None,
        'calibration_id':None,'expected':None,'observed':None,'event_bag_s':None,
        'official_time_s':None,'notes':None}
    save(a.dest/'run.json',manifest)
    print('저장 경로',a.dest,'/ 녹화 종료는 Ctrl+C 한 번. 데이터가 수신되는지 확인하세요.',flush=True)
    # The foreground ros2 process receives Ctrl+C directly and can flush metadata.
    os.execvp(cmd[0],cmd)

if __name__=='__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
