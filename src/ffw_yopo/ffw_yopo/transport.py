"""ZED compressed image transports. Keep the original header for exact matching."""
import struct

import cv2
import numpy as np


def decode_depth(msg):
    if 'compressedDepth' not in msg.format or bytes(msg.data[12:20]) != b'\x89PNG\r\n\x1a\n':
        raise ValueError('Expected PNG compressedDepth')
    png = cv2.imdecode(np.frombuffer(msg.data, np.uint8, offset=12), cv2.IMREAD_UNCHANGED)
    if png is None or png.ndim != 2 or png.dtype != np.uint16:
        raise ValueError('Invalid depth PNG')
    kind = msg.format.split(';')[0].strip()
    if kind == '16UC1':
        return png.astype(np.float32) * .001
    if kind != '32FC1':
        raise ValueError('Unknown depth encoding')
    _, a, b = struct.unpack_from('<iff', msg.data)
    if not np.isfinite([a, b]).all() or a <= 0:
        raise ValueError('Invalid inverse depth parameters')
    divisor = png.astype(np.float32) - b
    return np.divide(a, divisor, out=np.full(png.shape, np.nan, np.float32),
                     where=(png > 0) & (divisor > 0))
