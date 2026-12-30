"""Read-only interface to the hanyang_finals ROS 2 participant package."""
import re

STATUS = '/hanyang_finals/status'
MOTOR = '/motor'
EXPECTED = {
    'camera': ('/camera/image_raw', 'sensor_msgs/msg/Image'),
    'scan': ('/scan', 'sensor_msgs/msg/LaserScan'),
    'finals_status': (STATUS, 'std_msgs/msg/String'),
    'cmd_requested': (MOTOR, 'std_msgs/msg/Int16MultiArray'),
}
REASONS = {'todo': '기본 스켈레톤 · 판단 미구현', 'waiting_camera': '카메라 입력 대기',
           'waiting_lidar': '라이다 입력 대기', 'error': '주행 판단 예외'}


def configure(profile, topics, force=False):
    roles = profile['roles']
    if force or topics.get(STATUS) == EXPECTED['finals_status'][1]:
        profile.update(vehicle='hanyang_finals', lidar_front_deg=180, front_half_deg=18)
        for key, (name, typ) in EXPECTED.items():
            roles[key] = name if topics.get(name) == typ else None
    return profile


def parse_status(text):
    match = re.fullmatch(r'(preview )?(.+?) \| steer=(-?\d+) speed=(-?\d+)', text.strip())
    if not match:
        raise ValueError('본선 상태 문자열 형식 확인')
    preview, state, steer, speed = match.groups()
    return dict(state=state, preview=bool(preview), reason=REASONS.get(state),
                steer_limited=int(steer), speed_limited=int(speed),
                origin=STATUS, units='arduino', raw=text)


def motor_message(values):
    if len(values) < 2:
        raise ValueError('/motor에 조향·속도 쌍이 없습니다.')
    return dict(steer_ros=int(values[0]), speed_ros=int(values[1]), data=list(map(int, values)))

