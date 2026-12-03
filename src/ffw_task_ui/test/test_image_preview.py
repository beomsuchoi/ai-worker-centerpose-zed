from io import BytesIO
import threading
import time

from PIL import Image
import pytest

from ffw_task_ui import image_preview
from ffw_task_ui.image_preview import LatestImageDecoder, decode_image


def encoded_image(format='PNG'):
    image = Image.new('RGB', (300, 150))
    image.paste((255, 0, 0), (0, 0, 100, 150))
    image.paste((0, 255, 0), (100, 0, 200, 150))
    image.paste((0, 0, 255), (200, 0, 300, 150))
    data = BytesIO()
    image.save(data, format=format)
    return data.getvalue()


@pytest.mark.parametrize('format', ['JPEG', 'PNG'])
def test_decode_preserves_axis_colors_and_aspect(format):
    image = decode_image(encoded_image(format), (120, 90))
    assert image.size == (120, 60) and image.mode == 'RGB'
    for x, expected in [(20, (255, 0, 0)), (60, (0, 255, 0)), (100, (0, 0, 255))]:
        assert all(abs(a - b) <= 2 for a, b in zip(image.getpixel((x, 30)), expected))


def wait_result(decoder, key):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        result = decoder.take_result()
        if result is not None and result.key == key:
            return result
        time.sleep(.005)
    raise AssertionError(f'no decoded result for {key}')


def test_decode_error_recovers_on_next_frame():
    decoder = LatestImageDecoder()
    try:
        decoder.submit((1,), b'invalid JPEG', 10.0, (100, 100))
        assert wait_result(decoder, (1,)).error
        decoder.submit((2,), encoded_image(), 11.0, (100, 100))
        result = wait_result(decoder, (2,))
        assert not result.error and result.received_at == 11.0
        assert result.image.size == (100, 50)
    finally:
        decoder.close()
    assert not decoder._thread.is_alive()


def test_slow_decoder_drops_pending_backlog(monkeypatch):
    started, release = threading.Event(), threading.Event()
    processed = []

    def slow_decode(data, size):
        processed.append(data)
        if data == b'first':
            started.set()
            assert release.wait(3)
        return Image.new('RGB', size)

    monkeypatch.setattr(image_preview, 'decode_image', slow_decode)
    decoder = LatestImageDecoder()
    try:
        decoder.submit((1,), b'first', 1.0, (10, 10))
        assert started.wait(3)
        for index in range(2, 101):
            decoder.submit((index,), str(index).encode(), float(index), (10, 10))
        release.set()
        result = wait_result(decoder, (100,))
        assert result.received_at == 100.0
        assert processed == [b'first', b'100']
    finally:
        release.set()
        decoder.close()
