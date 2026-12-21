import struct

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage

from ffw_yopo.transport import decode_depth


def png(pixels, fmt, a=10100., b=-1009.):
    payload = cv2.imencode('.png', np.asarray(pixels, np.uint16))[1].tobytes()
    return CompressedImage(format=fmt + '; compressedDepth png',
                           data=struct.pack('<iff', 0, a, b) + payload)


def test_inverse_depth_and_holes():
    depth = decode_depth(png([[19191, 9091, 0]], '32FC1'))
    assert np.allclose(depth[0, :2], [.5, 1.])
    assert np.isnan(depth[0, 2])


def test_millimetres_converted_once():
    assert np.allclose(decode_depth(png([[0, 500, 1200]], '16UC1')), [[0., .5, 1.2]])


def test_bad_payload_or_parameters():
    with pytest.raises(ValueError):
        decode_depth(CompressedImage(format='32FC1; compressedDepth png', data=b'bad'))
    with pytest.raises(ValueError):
        decode_depth(png([[1000]], '32FC1', a=0))
