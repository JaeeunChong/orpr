"""Start or rejoin a loopback dashboard on the team Jetson using OpenSSH."""
import argparse
import http.client
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import time
import webbrowser

HERE = Path(__file__).resolve().parent
FILES = """app.py recording.py panel.html viewer.html debug.html field.py finals.py sensor_status.py
preview.py review.py inspect_run.py list_topics.py requirements.txt setup_local.py
test_finals.py test_kit.py test_review.py test_dashboard.py test_recording.py clip_bag.py unpack_case.py""".split()

# Stdin contains only a fixed list of dashboard files. Each app session gets its own
# directory so reconnecting cannot replace code under a running recorder.
BOOT = r"""
import fcntl, json, os, re, subprocess, sys, tempfile, time
from pathlib import Path
os.umask(0o077)
payload=json.load(sys.stdin)
root=Path.home()/'.local/share/hy-rider'
root.mkdir(parents=True,exist_ok=True)
gate=(root/'start.lock').open('a')
fcntl.flock(gate,fcntl.LOCK_EX)
state=root/'session.json'
if state.exists():
    info=json.loads(state.read_text())
    try:
        os.kill(info['pid'],0)
        if b'app.py' in Path('/proc',str(info['pid']),'cmdline').read_bytes():
            print(info['url'])
            sys.exit(0)
    except (ProcessLookupError,FileNotFoundError):
        pass
    state.unlink()
release=Path(tempfile.mkdtemp(prefix='app-',dir=root))
for name,body in payload.items():
    if not re.fullmatch(r'[a-z0-9_]+\.(py|html|txt)',name):raise ValueError(name)
    (release/name).write_text(body,encoding='utf8')
env=dict(os.environ,ORPR_SESSION=str(state),ORPR_HEADLESS='1',ORPR_JETSON='1',
         ORPR_DRIVE_REPO=str(Path.home()/'hanyang_finals'))
log=release/'service.log'
with log.open('w') as f:
    app=subprocess.Popen([sys.executable,'app.py'],cwd=release,env=env,stdin=subprocess.DEVNULL,
                         start_new_session=True,stdout=f,stderr=f)
for _ in range(100):
    if app.poll() is not None:break
    if state.exists() and state.stat().st_size:
        try:
            info=json.loads(state.read_text())
            print(info['url'])
            sys.exit(0)
        except ValueError:pass
    time.sleep(.05)
sys.exit('Jetson 앱 시작 실패 · '+str(log))
"""
SETUP = """
set -e
source /opt/ros/humble/setup.bash
for file in "$HOME/ros2_ws/install/setup.bash" "$HOME/hanyang_finals/install/setup.bash"; do
    if test -f "$file"; then source "$file"; fi
done
"""
PREVIEW = """
ros2 pkg prefix hanyang_finals >/dev/null || { echo 'Jetson에 본선 패키지를 먼저 빌드하세요.' >&2; exit 1; }
names=$(ros2 node list)
if echo "$names" | grep -Eq '/(track_camera|sllidar_node|track_drive|track_motor_serial)$'; then
    echo '기존 본선 노드를 발견해 중복 실행을 건너뜁니다.' >&2
    exit 0
fi
exec ros2 launch hanyang_finals drive.launch.py enable_motion:=false camera_device:=/dev/video0 lidar_port:=/dev/ttyUSB0
"""


def remote(script):
    return 'bash -c ' + shlex.quote(script)


def ready(port, path):
    client = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        client.request('GET', path)
        return client.getresponse().status == 200
    except (OSError, http.client.HTTPException):
        return False
    finally:
        client.close()


def run(args, directory):
    target = args.target
    control = ['ssh', '-S', directory+'/socket', '-o', 'ConnectTimeout=6',
               '-o', 'ServerAliveInterval=10', '-o', 'ServerAliveCountMax=3',
               '-o', 'ForwardAgent=no', '-o', 'ForwardX11=no']
    print('Jetson 연결 · '+target+' · SSH 인증은 터미널에서 진행합니다.', flush=True)
    subprocess.run(control+['-MNf',target],check=True)
    preview = None
    try:
        payload={f:(HERE/f).read_text(encoding='utf8') for f in FILES}
        command=remote(SETUP+'exec python3 -c '+shlex.quote(BOOT))
        reply=subprocess.run(control+['-T',target,command],input=json.dumps(payload).encode(),
                             stdout=subprocess.PIPE,timeout=40,check=True)
        match=re.fullmatch(r'http://127\.0\.0\.1:(\d{1,5})(/[a-zA-Z0-9_-]{20,64}/)',
                           reply.stdout.decode().strip().splitlines()[-1])
        if not match:raise RuntimeError('Jetson 시작 응답 확인 필요')
        port=int(match[1])
        bind=f'127.0.0.1:{port}:127.0.0.1:{port}'
        subprocess.run(control+['-O','forward','-L',bind,target],check=True)
        if not ready(port,match[2]):raise RuntimeError('SSH 포트 전달 또는 앱 응답 확인 필요')
        if args.preview:
            preview=subprocess.Popen(control+['-tt',target,remote(SETUP+PREVIEW)])
            time.sleep(5)
        url=match[0]
        print('현장 대시보드  '+url+'\n디버깅 창  '+url+'debug.html',flush=True)
        print('접속 주소는 공유하지 마세요. Ctrl+C는 터널을 닫습니다. 녹화 종료는 앱에서 확인하세요.',flush=True)
        if not args.no_browser:
            webbrowser.open_new_tab(url)

        while True:
            time.sleep(5)
            if not ready(port,match[2]) and not ready(port,match[2]):
                print('앱 종료 또는 연결 끊김 · 같은 명령으로 재접속할 수 있습니다.')
                break
    finally:
        if preview and preview.poll() is None:
            preview.terminate()
        subprocess.run(control+['-O','exit',target],check=False,timeout=5)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target',default='huins@192.168.100.1')
    parser.add_argument('--preview',action='store_true',help='기존 노드가 없으면 본선 판단 전용 모드를 시작')
    parser.add_argument('--no-browser',action='store_true')
    args=parser.parse_args()
    if not re.fullmatch(r'(?:[A-Za-z0-9_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9_.-]*',args.target):
        parser.error('대상은 사용자@주소 형식으로 지정하세요.')
    try:
        with tempfile.TemporaryDirectory(prefix='hyr-',dir='/tmp') as directory:
            run(args,directory)
    except KeyboardInterrupt:
        pass
    except (OSError,RuntimeError,subprocess.SubprocessError) as exc:
        sys.exit('연결 실패 · 유선 IPv4, Jetson SSH와 ROS Humble 환경을 확인하세요. '+str(exc)[:150])

