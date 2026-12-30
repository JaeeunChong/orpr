"""Cheap recording checks. Never open an active bag database or publish messages."""
import json
from zipfile import ZIP_STORED, ZipFile

DATA = {'.db3', '.mcap'}
AUX = {'run.json', 'profile.json', 'topics.json', 'publishers.json', 'marks.jsonl',
       'system.csv', 'review_notes.json', 'qos.yaml'}


def bag_files(run):
    bag = run / 'bag'
    if bag.is_symlink():
        return []
    return sorted(f for f in bag.glob('*') if not f.is_symlink() and f.is_file()
                  and (f.name == 'metadata.yaml' or f.suffix in DATA))


def check_run(run):
    """Check the declared segments and per-topic counts, not stream continuity."""
    result = dict(level='warn', issues=[], counts={}, duration=None, files=0, size=0)
    issues = result['issues']
    files = bag_files(run)
    sizes = {f.name: f.stat().st_size for f in files if f.suffix in DATA}
    result.update(files=len(sizes), size=sum(sizes.values()))
    if not sizes or not all(sizes.values()):
        issues.append('원본 파일 없음 또는 0바이트')
    meta = run/'bag/metadata.yaml'
    if meta not in files or not meta.stat().st_size:
        issues.append('메타데이터 없음 · 녹화 로그 확인')
        return result
    try:
        if meta.stat().st_size > 4 * 1024**2:
            raise ValueError('metadata too large')
        try:
            from yaml import safe_load
        except ImportError:
            from ruamel.yaml import YAML
            safe_load = YAML(typ='safe').load
        info = safe_load(meta.read_text(encoding='utf8'))['rosbag2_bagfile_information']
        paths = info['relative_file_paths']
        if not paths or set(paths) != set(sizes) or len(paths) != len(sizes):
            issues.append('분할 파일 목록 불일치')
        counts = result['counts']
        for item in info['topics_with_message_count']:
            name = item['topic_metadata']['name']
            count = int(item['message_count'])
            if not isinstance(name, str) or count < 0:
                raise ValueError('invalid topic')
            counts[name] = counts.get(name, 0) + count
        if not sum(counts.values()) or sum(counts.values()) != int(info['message_count']):
            issues.append('전체 메시지 없음 또는 합계 불일치')
        result['duration'] = round(int(info['duration']['nanoseconds']) / 1e9, 2)
        cfg = json.loads((run/'profile.json').read_text(encoding='utf8'))
        requested = {v for v in cfg['roles'].values() if v} | set(cfg.get('extra', []))
        if not requested:
            issues.append('녹화 대상 미확인')
        missing = [n for n in sorted(requested) if not counts.setdefault(n, 0)]
        if missing:
            issues.append('기록 0건 · ' + ', '.join(missing))
    except ImportError:
        issues.append('YAML 도구 없음 · 건수 미확인')
    except Exception:
        issues.append('메타데이터 또는 녹화 설정 해석 실패')
    if not issues:
        result['level'] = 'ok'
    return result


def backup_files(run):
    # Only the raw recording and its annotations, never unrelated user files.
    return bag_files(run) + [f for f in sorted(run.iterdir()) if f.name in AUX
                             and not f.is_symlink() and f.is_file()]


def write_backup(stream, run, files):
    # Stream without a second multi-GB copy on the Jetson.
    with ZipFile(stream, 'w', compression=ZIP_STORED, allowZip64=True) as out:
        for f in files:
            out.write(f, f.relative_to(run.parent))


class Growth:
    def __init__(self, start):
        self.start = self.changed = start
        self.first = self.size = 0
        self.grew = False

    def sample(self, now, size, free):
        if size > self.size:
            self.changed = now
            if self.size:
                self.grew = True
            else:
                self.first = now
        self.size = size
        stagnant = now - self.changed
        elapsed = now - self.first
        # This is an estimate from file growth. Buffering can produce plateaus.
        seconds = (int(free * elapsed / size) if self.grew and elapsed >= 5
                   and size and stagnant < 8 else None)
        alerts = []
        if free < 5*2**30 or (seconds is not None and seconds < 120):
            alerts.append('저장 공간 부족 · 녹화 종료 준비')
        if not size and stagnant >= 15:
            alerts.append('파일 생성 대기 15초 이상 · 녹화 로그 확인')
        elif size and stagnant >= 8:
            alerts.append('파일 크기 8초 이상 정체 · 수신과 로그 확인')
        return dict(seconds=seconds, alerts=alerts, growing=self.grew and stagnant < 8)
