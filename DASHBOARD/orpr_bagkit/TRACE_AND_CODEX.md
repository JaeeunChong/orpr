# 판단 근거를 남기는 방법

## 먼저 확인할 것

현재 팀 차량의 API는 모릅니다. 기존 센서와 제어 인터페이스는 유지합니다. ROS 2가 있고 Python 노드에서 판단을 추적할 필요가 있을 때만 trace_log.py를 연결합니다. 이 모듈은 진단용 String을 발행하며 명령을 보내지 않습니다. 본선 규정에 맞는지, 기록 부하가 어떤지는 실제 환경에서 확인합니다.

## 기록 계약 제안

한 주행의 모든 모듈이 공유할 센서 기준을 먼저 맞춥니다. 카메라 header.stamp와 스캔의 첫 광선 시각, bag 수신 시각, 처리 시간은 서로 다른 정보입니다. 밝기나 명령 차이는 같은 프레임과 연결한 후에 해석합니다. 센서 시계가 불일치하면 동기화 근거를 확인할 때까지 지연을 결론내리지 않습니다.

다음은 Python ROS 2 노드 내부에 넣을 때의 예시입니다. 변수들은 실제 코드에 맞춰 연결하며, 얻지 못하는 값은 생략합니다. USB 직렬로 전송했다는 사실도 조향 피드백을 뜻하지 않습니다.

```python
from trace_log import Trace
# 노드 생성 시 한 번
self.trace = Trace(self)
# 입력을 사용한 명령의 실제 전송 결과를 확인한 시점
self.trace.log(
    source_ns=str(image_stamp_ns),
    scan_ns=str(scan_stamp_ns),
    mission=mission_code, lap=int(lap), state=state_name, reason=decision_reason,
    transition=transition_if_changed,  # 상태가 바뀐 순간만 문자열
    lane_confidence=float(confidence),
    target_x=float(pixel_x / image_width), target_y=float(pixel_y / image_height),
    latency_ms=float(processing_ms), units="arduino",
    steer_requested=int(request), steer_sent=int(sent_steer),
    speed_sent=int(sent_speed), sent_ns=str(actual_send_time_ns)
)
```

- 기본 토픽은 /orpr/trace, 타입은 std_msgs/msg/String 안의 JSON입니다. 예시일 뿐입니다. Trace.log가 자동으로 seq, log_ns, mono_ns와 logger_errors를 붙입니다. 스레드 한 곳에서 실제 전송마다 한 번만 기록하는 것을 권합니다. 전송 실패 시 sent 값은 비우고 이유를 기록합니다.
- source_ns는 실제 사용한 원본 이미지 시각입니다. 나노초 절대 시각은 10진 문자열로 유지합니다. 목표점은 원본 영상에서 정규화한 좌표입니다. 양수인 시각이 정확히 일치할 때만 표시됩니다. 정규화 좌표를 알 수 없으면 생략합니다.
- 신뢰도는 해당 알고리즘에서 정의한 0~1 점수입니다. 검출 점수가 없으면 만들지 않습니다. latency_ms는 팀에서 정의한 해당 처리 구간의 단조 시계 차이입니다. Python 숫자와 문자열을 사용하고 NaN, Inf, numpy 스칼라는 유효한 값 또는 null로 변환합니다.
- units가 arduino이고 send_ok가 true이며 실제 전송값이 있을 때만 OT 50쪽의 45~135 조향, 90~119 속도, 연속 명령당 조향 차이 15를 점검합니다. 누락된 순번은 건너뜁니다. 샘플링된 로그에는 이 검사를 적용하지 마세요. 30 Hz 송신 여부는 sent_ns 간격과 차량 코드를 대조합니다. 센서 또는 trace 수신 속도와 구분합니다.
- 권장 확장 필드에는 이미지 수신·추론·판단·큐 대기·전송 시각, 입력 프레임 재사용 횟수, ROI와 좌우 경계, 신호 색과 등화 위치, 가로선·체커보드 검출, 콘 좌우 좌표, 차로별 장애물 후보, 선택한 상태 전환 조건, 감속·출력 제한 사유, 단속 진입·종료 추정 시각, 통신 오류와 watchdog 상태가 있습니다. 현재는 추가 필드를 원문과 debug.jsonl에서 봅니다.
- 노출·게인·화이트밸런스가 자동으로 바뀌면 시작 설정만으로는 부족합니다. 카메라 메타데이터 토픽이 있을 때 함께 녹화하거나 획득 시각과 묶은 상태를 남깁니다. 탑재 위치·각도, 보정 파일, 차로 폭과 카메라 지면 좌표 변환도 버전별로 정리합니다.
- 처리 결과를 매 프레임 이미지로 중복 저장하면 부하가 커집니다. 원본과 좌표·판단값을 우선하고 디버그 영상은 선택합니다. 시험 전후의 녹화 부하도 비교합니다.

## 대회에 맞춘 선택 필드

기존 판단 코드에서 이미 계산한 항목만 남깁니다. 미션 코드는 구간 찾기용 문자열이며 차량의 내부 상태 이름은 state에 별도로 둡니다. 수동 표식만으로도 구간을 검토할 수 있습니다.

| mission | 로그 필드와 단위 |
|---|---|
| lane | lane_confidence 0~1, lane_selected 문자열, center_crossed 참·거짓 |
| signal | signal 문자열, stop_offset_m 추정 오차, stopped 실측 정지 여부 |
| cones | entry_cone 진입 콘 판정, cone_left·cone_right 좌우 후보 개수, gap_m 통로 폭, center_error_m 중심 오차 |
| rejoin | rejoin 복귀 상태, lane_stable_s 차선 유지 시간, center_error_m |
| avoid | occupied 점유 차로, lane_selected 선택 차로, vehicle_m 후보 거리, clearance_m 측면 여유 |
| zone | zone_s 경과 시간, zone_start_s·zone_end_s는 bag 기준 초로 변환 가능한 경우만 입력 |
| finish | 결승선 상태와 확정된 구간 소요 시간 zone_s. 공식 IR 시간은 사람이 별도 입력 |

- speed_mps는 실측 가능한 속도입니다. speed_sent는 명령값입니다. 단위와 근거를 기록해 두세요. 표준 센서 토픽을 저장해도 사용자 노드의 판단 결과가 자동 생성되지는 않습니다.
- lanes는 정규화한 영상 좌표의 선 목록입니다. 예를 들어 두 선분은 [[[0.15,0.95],[0.41,0.5]],[[0.87,0.95],[0.58,0.5]]] 형태입니다. boxes는 x, y, w, h, label을 가진 사각형 목록입니다. 원본 좌측 상단을 (0,0), 우측 하단을 (1,1)로 사용합니다. 실제 입력의 source_ns가 필요합니다.
- objects는 right_m, forward_m, label, basis를 갖는 후보의 목록입니다. 스캔 원점 기준, 화면 회전 보정 후 축과 일치하는 위치를 사용합니다. scan_ns가 일치할 때만 이름을 표시합니다. basis에 카메라 검출 ID와 변환 근거 등을 남기세요. 시각 일치만으로 공간 정합을 보장하지 않습니다. 배경 벽과 물체를 구분할 근거가 없다면 이 필드를 생략합니다.
- ‘묶음 메모’로 남긴 관찰자 추정은 메모와 선택 구간의 이벤트에 기록됩니다. 좌표, 폭, 점 수, 스캔 헤더, 회전 설정과 함께 human_hypothesis로 구분합니다. 차량 판단 노드에 입력되지 않습니다.

## Codex에 넘기는 순서

1. 눈으로 실패 장면을 찾고 ‘오른쪽 흰 선이 사라졌는데 목표점이 왼쪽으로 이동했다’처럼 관찰과 기대 동작을 적습니다. 가설은 별도로 남깁니다.
2. ‘이 미션 선택’ 또는 그래프 드래그로 범위를 잡고 ‘구간 저장’를 누릅니다. 범위가 없으면 현재 시각 전 5초, 후 3초를 제안합니다. 메모·이벤트·밝기와 함께 판단·LiDAR·축소 JPEG·주행 조건의 포함 여부를 고릅니다. 기본은 판단·이벤트·메모·밝기·배터리 기록이며 LiDAR 점과 영상·주행 조건·ROS INFO는 선택합니다. 처음에는 ‘원인 분석만’을 권합니다. 더 촘촘한 영상이 필요하면 기록 관리에서 중심 시각을 넣어 다시 분석하세요.
3. JSON과 관련 코드 버전을 로컬 Codex 작업공간에서 열어줍니다. Codex는 `python3 unpack_case.py case.json case_readable`로 표와 샘플 JPEG, 판단 JSONL을 꺼낼 수 있습니다. 원본 픽셀 검증에는 구간 폴더 안의 PNG와 CSV를 사용합니다. 복잡한 상태 전환은 이전 구간이나 전체 bag까지 확인합니다.
4. 주행 폴더, 캡처, 현장 메모는 비공개로 관리하세요. 파일 이름과 얼굴, 다른 팀 정보, 인증정보가 포함되지 않았는지 확인하고 공유합니다. 도구는 외부로 자동 전송하지 않습니다.

### 복사해 쓰는 분석 요청

> 먼저 코드를 바꾸지 말고 기록 품질부터 확인해 주세요. 사람의 관찰, 수치로 확인되는 사실, 원인 가설, 추가 실험을 구분하세요. 센서 획득 시각과 수신 시각을 구별하고, 실제 판단에 사용한 원본 프레임과 스캔을 추적하세요. 입력 이상, 인식, 상태 전환, 경로 선택, 명령 제한, 전송, 실제 차량 반응 중 가장 먼저 예상과 달라진 구간을 근거 시각과 함께 보여 주세요. 확인할 수 없는 단계는 미확인으로 표시하고 대안 가설도 제시하세요. 가장 작은 변경과 정상·실패 데이터 양쪽의 비교 방법을 제안하세요. 재생 중 실제 차량에 명령을 보내지 마세요.

수정 전후 같은 센서 입력으로 검출과 판단 차이를 확인합니다. 별도 실차 주행 A와 B는 제어 반응을 보완하는 자료이며, 조명·속도·배터리가 달라졌다면 알고리즘 효과만을 분리할 수 없습니다.


## 전송 및 상태 기록 필드

- seq는 로그 호출 순번입니다. cmd_seq는 실제 전송 시도 순번으로 실패에도 증가시킵니다. send_ok는 결과가 확인될 때만 불리언으로 기록합니다. 실패 시 send_error와 시도값을 보존합니다. steer_requested, steer_limited, steer_sent와 speed_requested, speed_limited, speed_sent를 구분합니다.
- sent_ns는 10진 문자열, sent_clock은 동일한 시계와 기기 인스턴스를 구별할 수 있는 식별자로 둡니다. 연속 명령이고 같은 시계의 성공 전송일 때만 간격을 비교합니다. command_phase는 확인된 시작과 종료에만 start 또는 end로 둡니다. feedback은 장치 측에서 확인한 응답입니다.
- lane_detected의 명시적인 false는 차선 미검출 시작을 표시합니다. lane_confidence가 낮다는 이유로 실제 이탈로 집계하지 않습니다.
- battery_pct는 0~100 숫자, cpu_pct, gpu_pct, ram_pct, temperature_c는 실제 장치에서 읽을 수 있는 경우만 제공합니다. 미수집 값을 0으로 채우지 마세요. 실제 스켈레톤을 확인한 뒤 필드 단위와 타임스탬프를 다시 확인합니다.
