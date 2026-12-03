"""Optional display parser. Parsing never determines Trigger success."""
import math
import re

NUMBER = r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?'
ITEM = re.compile(rf'\s*\(\s*({NUMBER})\s*,\s*({NUMBER})\s*,\s*({NUMBER})\s*\)(?:\s*,\s*yaw\s*=\s*({NUMBER})\s+deg)?\s*')


def parse_capture(message):
    """Return (x,y,z,yaw-or-None) tuples only after validating the whole response."""
    match = re.fullmatch(r'captured ([1-9]\d*) (.+?):\s*(.+)', message)
    if not match:
        raise ValueError('unsupported capture header')
    items = match[3].split(';')
    if len(items) != int(match[1]):
        raise ValueError('capture count mismatch')
    points = []
    for item in items:
        parsed = ITEM.fullmatch(item)
        if not parsed:
            raise ValueError('invalid coordinate/yaw item')
        values = tuple(float(v) if v is not None else None for v in parsed.groups())
        if not all(v is None or math.isfinite(v) for v in values):
            raise ValueError('non-finite value')
        points.append(values)
    return tuple(points)
