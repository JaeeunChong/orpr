# HY-RIDER 자율주행 시뮬레이터

Windows에서 F1TENTH Gym으로 대회 주행을 재현하고 Expert 시연을 저장한다. 물리 90 Hz, 제어 30 Hz, 카메라 20 Hz, LiDAR 5.5 Hz를 사용한다. ROS 2 설치는 필요 없다. 학습 코드와 모델은 포함하지 않는다.

## 저장소에서 시작하기

저장소를 처음 받을 때 아래 두 줄을 실행한다. 이미 복제한 경우 lsm 브랜치의 SIMULATION 폴더로 이동한다. 이후 명령은 모두 이 폴더 기준이다.

```shell
git clone --branch lsm --single-branch https://github.com/JaeeunChong/orpr.git
cd orpr/SIMULATION
```

Python 3.10.11과 [고정 패키지 목록](requirements.txt)을 사용한다. 물리 엔진은 [고정 커밋](https://github.com/f1tenth/f1tenth_gym/tree/4fdb9c7e6fb7c701290f4dc18377d07c1681724f)의 실행 소스를 포함하므로 별도 Git 서브모듈 초기화는 필요 없다.

## Ubuntu 데스크톱 설치 및 실행 (직접 검증 전)

x86-64용 Python 3.10.11과 venv, pip를 먼저 준비한다. 기본 python3.10이 다른 패치 버전이면 아래 python3.10을 3.10.11 인터프리터 경로로 바꾼다. OpenGL 및 X11 라이브러리는 pyglet이 사용한다.

```bash
sudo apt update
sudo apt install -y libgl1 libglu1-mesa libx11-6 libxext6 libxrender1 libxinerama1 libxcursor1 libxi6 fonts-dejavu-core
python3.10 -c "import sys; assert sys.version_info[:3] == (3,10,11)"
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install pip==24.0 setuptools==65.5.0 wheel==0.38.4
python -m pip install --no-build-isolation -r requirements.txt
python -m pip check
python simulator.py
```

웹 서버를 Ctrl+C로 종료한 뒤 아래처럼 실행한다. Linux에서는 Windows 가상환경을 복사하지 않는다. GUI 없는 서버에서 디스플레이 오류가 발생하면 xvfb와 xauth를 설치하고 명령 앞에 xvfb-run -a를 붙인다. 운영체제별 글꼴에 따라 합성 영상의 표지판 글자 픽셀이 다를 수 있다. GPU 드라이버와 학습 프레임워크는 이번 시뮬레이터 의존성에 포함되지 않는다.

```bash
python simulator.py --headless --mode fast --scenario 3 --obstacles Mixed --seed 1 --record
# 출력된 log 디렉터리를 인수로 지정한다.
python check_rtf.py "logs/세션명"
```

## 추가 검증 도구

기본 설치 후 같은 가상환경에서 실행한다. 검증 스크립트는 생성 지도를 공유하므로 서로 동시에 실행하지 않는다.

- verify_sim.py --demo는 센서 및 LAP 1, verify_race.py는 미션 전환, verify_expert.py와 verify_fusion.py는 폐루프 주행을 검사한다.
- verify_web.py와 capture_fusion.py 및 profile_rtf.py는 별도 Chrome과 Playwright가 필요하다. 가상환경에서 `python -m pip install playwright==1.66.1`을 실행하고 Chrome을 준비한다. profile_rtf.py에는 결과 파일용 태그를 지정한다.
- 웹 검증과 캡처 전 `python -c "from pathlib import Path; Path('fusion_results').mkdir(exist_ok=True)"`를 실행한다. 예시 명령은 `python verify_web.py`와 `python profile_rtf.py local`이다.
- 검증용 포트 18765~18768을 비워 둔다. 기록과 평가 결과는 로컬에만 보관한다.


## Windows 설치 및 웹 실행

64비트 Windows에 Python 3.10.11 x64를 설치한다. PowerShell에서 저장소의 SIMULATION 폴더로 이동한 뒤 실행한다. 쓰기 가능한 짧은 경로를 권장한다.

```powershell
.\setup_windows.bat
.\run_windows.bat
```

설치에는 PyPI 연결이 필요하다. 설치 스크립트가 .venv를 만들고 구버전 Gym 설치에 필요한 pip 24.0, setuptools 65.5.0, wheel 0.38.4를 먼저 설치한다. requirements.txt에 고정한 버전과 포함된 f110_gym 0.2.1을 사용한다. 로컬 편집 설치이므로 f1tenth_gym 폴더를 유지한다. 저장소를 옮기면 가상환경을 다시 만든다.

브라우저에서 http://127.0.0.1:8765 를 연다. 다른 서버가 사용 중이면 `.\run_windows.bat --port 8766`으로 포트를 바꾼다. 첫 실행 시 지도 생성 및 Numba 컴파일에 시간이 걸린다. 시나리오와 장애물을 선택하고 Expert 데모를 실행한다. 수동 주행과 알고리즘 테스트는 별도 모드다. 기록을 끈 뒤 터미널에서 Ctrl+C로 종료한다.

## Expert 데이터 수집

```powershell
.\run_windows.bat --headless --mode fast --scenario 3 --obstacles Mixed --seed 1 --record
```

웹 서버 없이 FULL RACE 한 번을 실행한다. 종료 후 출력되는 JSON의 log 경로를 확인한다. 기록을 생략하려면 --record를 뺀다. fast는 실시간 대기만 해제하며 시뮬레이션 시간 기준 센서 주기는 같다.

|옵션|의미|
|---|---|
|--scenario|1 차선 주행, 2 미션 주행, 3 FULL RACE|
|--mode|realtime 실시간, fast 고속|
|--obstacles|Vehicle 차량 두 대, Cone 콘 두 개, Mixed 각 한 개, Random 세 구성 중 하나|
|--seed|1 기본 배치, 2 이상 재배치. 같은 설정과 Seed로 재현|
|--record|세션별 logs 하위 폴더에 비동기 저장|

다른 배치에서 수집하는 예시와 직전 FULL RACE 기록 검증 명령이다. 동시에 여러 프로세스로 같은 maps 폴더에 쓰지 않는다.

```powershell
.\run_windows.bat --headless --mode fast --scenario 3 --obstacles Random --seed 7 --record
$session = Get-ChildItem .\logs -Directory | Sort-Object Name -Descending | Select-Object -First 1
.\.venv\Scripts\python.exe check_rtf.py $session.FullName
```

check_rtf.py는 처음부터 끝까지 연속 기록한 정상 FULL RACE를 대상으로 프레임 번호와 시각, PNG, 스캔 길이, 명령, 이탈, 완주를 검사한다. 중간에 기록을 시작한 세션에는 적용하지 않는다.

## 로그 읽기

logs 아래 실행 시각별 폴더에 config.json과 센서 및 제어 파일을 저장한다. JSONL은 한 줄에 JSON 객체 하나다. t는 시뮬레이션 초, seq는 1부터 시작한다. 초기 관측이 포함된다.

|파일|구조 및 단위|
|---|---|
|camera.jsonl|seq, t, received, delay, period, data. data는 세션 폴더 기준 frame_XXXXXX.png 경로. RGB PNG 640×480. OpenCV imread는 BGR, Pillow RGB는 채널 순서를 뒤집어 사용|
|lidar.jsonl|같은 시각 필드와 data 안의 ranges 1,455개(m), angle_min, angle_increment(rad), range_min, range_max, scan_time 등. 무반환은 JSON null, 런타임에서는 무한대|
|expert.jsonl|30 Hz 시연. t, phase, mission, lap, camera, lidar, sync, local_waypoint, target_speed, command, lateral_error, valid, collision, outside|
|commands.jsonl|실제 전달 명령, 센서 번호, status, compute_ms|
|events.jsonl|미션 전환 시각과 이벤트, 전환 사유|
|ground_truth.jsonl|평가용 차량 자세, 장애물 계획 및 단면, 최소 간격, 실제 속도, 미션과 구간단속 결과|
|config.json|해당 세션의 설정|

expert 행의 camera와 lidar를 각 센서 파일의 seq와 연결한다. 행 번호로 결합하지 않는다. sync.dt는 camera_t − scan_t이며 초 단위다. 여러 제어 샘플이 같은 관측을 재사용할 수 있다. valid와 미션 상태를 확인하고 학습 및 평가 세션은 Seed 기준으로 분리하는 편이 좋다.

- local_waypoint는 후륜축 중앙 기준 [전방 x, 좌측 y] 미터다. 목표가 없으면 null일 수 있다.
- target_speed는 Expert 목표 속도(m/s)다. 실제 주행 속도는 ground_truth의 speed다.
- command는 정수 [steer, speed]다. 조향은 45 좌회전, 90 직진, 135 우회전이고 연속 변화량 한도는 15다. 속도 90은 정지이며 전진 권장 범위는 98~119다. 중립은 [90, 90]이다.

## 향후 모델 연동

[algorithm.py](algorithm.py)의 compute_command(image, scan)가 알고리즘 테스트 모드의 진입점이다. image는 NumPy uint8 BGR 배열로 shape은 (480, 640, 3)이다. scan은 [adapter.py](adapter.py)의 LaserScan이다. 원본 정면은 180°다. scan_points(scan)은 유효한 거리를 전방 x, 좌측 y로 변환하므로 추가 회전하지 않는다.

반환 형식은 (steer, speed, status)이며 마지막 값은 문자열이다. 현재 기본 구현은 중립을 반환한다. 모델이 목표점과 목표 속도를 출력한다면 제어 명령으로 변환한 뒤 반환해야 한다. Expert는 정답 경로를 사용할 수 있으나 실제 알고리즘의 입력에 ground_truth, 미션 정답, 경로 및 장애물 좌표를 넣지 않는다. 센서 시각 확인용 /sync와 웹 상태는 별도 진단 경로다.

## 배포 범위

[외부 코드 및 라이선스](THIRD_PARTY.md)를 확인한다. 가상환경, 생성 지도, 캐시, 로그 및 학습 결과는 Git에서 제외한다. 팀 데이터는 별도 저장소에서 관리한다.
