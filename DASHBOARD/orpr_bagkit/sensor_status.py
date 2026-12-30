"""Shared conversions for ROS messages. Preserve unknown values as None."""
import math


def battery_state(msg):
    def number(key):
        v = getattr(msg, key, None)
        return round(float(v), 4) if v is not None and math.isfinite(v) else None

    level = number('percentage')
    return dict(present=bool(msg.present), voltage_v=number('voltage'),
                current_a=number('current'), temperature_c=number('temperature'),
                percent=round(level * 100, 1) if level is not None and 0 <= level <= 1 else None,
                status=int(msg.power_supply_status), health=int(msg.power_supply_health))


def diagnostic_state(msg):
    return [dict(level=int.from_bytes(s.level, 'little') if isinstance(s.level, bytes) else int(s.level),
                 name=str(s.name), message=str(s.message)) for s in msg.status]

