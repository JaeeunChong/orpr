"""Local, raw CDR copy for an explicitly selected interval. No ROS runtime."""
from rosbags.rosbag2 import Reader, Writer, StoragePlugin
from rosbags.typesys import Stores, get_typestore


def clip(run, out, start_s, end_s, topics, distro):
    if not topics:
        raise ValueError('선택한 토픽이 없습니다.')
    store = get_typestore(Stores('ros2_' + distro.lower()))
    with Reader(run / 'bag') as src:
        first = src.start_time + round(start_s * 1e9)
        stop = src.start_time + round(end_s * 1e9) + 1
        selected = [c for c in src.connections if c.topic in topics]
        if not selected or stop <= first:
            raise ValueError('저장할 구간 또는 토픽을 확인하세요.')
        mapped = {}
        count = 0
        with Writer(out, version=9, storage_plugin=StoragePlugin.MCAP) as dest:
            for c, t, raw in src.messages(connections=selected, start=first, stop=stop):
                if c.id not in mapped:
                    if c.msgdef.data and c.digest:
                        definition = dict(msgdef=c.msgdef.data, rihs01=c.digest)
                    else:
                        definition = dict(typestore=store)
                    mapped[c.id] = dest.add_connection(
                        c.topic, c.msgtype, serialization_format=c.ext.serialization_format,
                        offered_qos_profiles=c.ext.offered_qos_profiles, **definition)
                dest.write(mapped[c.id], t, raw)
                count += 1
    if not count:
        raise ValueError('구간에서 선택 토픽을 수신한 기록이 없습니다.')
    return count

