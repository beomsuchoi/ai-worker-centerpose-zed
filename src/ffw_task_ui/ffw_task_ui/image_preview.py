"""Bounded compressed-image decoding and a read-only Tk preview."""
from dataclasses import dataclass
from io import BytesIO
import threading
import time
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageTk


@dataclass
class DecodedFrame:
    key: tuple
    received_at: float
    image: object = None
    error: str = ''


def decode_image(data, size):
    """Decode JPEG/PNG without changing RGB channels or stretching the image."""
    with Image.open(BytesIO(data)) as source:
        if source.format not in ('JPEG', 'PNG'):
            raise ValueError('Expected a JPEG or PNG CompressedImage')
        if source.width * source.height > 16_777_216:
            raise ValueError('Preview image exceeds 16 megapixels')
        source.thumbnail(size, Image.Resampling.BILINEAR)
        return source.convert('RGB')


class LatestImageDecoder:
    """One active decode, one replaceable pending frame, and one result."""

    def __init__(self):
        self._condition = threading.Condition()
        self._pending = None
        self._result = None
        self._closed = False
        self._thread = threading.Thread(target=self._run, name='task-ui-image', daemon=True)
        self._thread.start()

    def submit(self, key, data, received_at, size):
        with self._condition:
            if not self._closed:
                self._pending = (key, data, received_at, size)
                self._condition.notify()

    def take_result(self):
        with self._condition:
            result, self._result = self._result, None
            return result

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._pending is not None)
                if self._closed:
                    return
                key, data, received_at, size = self._pending
                self._pending = None
            try:
                result = DecodedFrame(key, received_at, image=decode_image(data, size))
            except Exception as exc:
                result = DecodedFrame(key, received_at, error=str(exc))
            with self._condition:
                if self._closed:
                    return
                self._result = result

    def close(self):
        with self._condition:
            self._closed = True
            self._pending = self._result = None
            self._condition.notify()
        self._thread.join(timeout=0.5)


class ImagePreview(ttk.Frame):
    """Displays an upstream overlay; never issues task commands or draws poses."""

    def __init__(self, parent, topic):
        super().__init__(parent, padding=8)
        ttk.Label(self, text=f'Image topic: {topic}', wraplength=800).pack(anchor='w')
        legend = ttk.Frame(self)
        legend.pack(fill='x', pady=(3, 3))
        ttk.Label(legend, text='Object axes:').pack(side='left', padx=(0, 8))
        for text, color in [('X red', '#b91c1c'), ('Y green', '#15803d'), ('Z blue', '#1d4ed8')]:
            ttk.Label(legend, text=text, foreground=color).pack(side='left', padx=(0, 12))
        ttk.Label(self, text='Live stream · independent of task selection · not the captured frame',
                  wraplength=800).pack(anchor='w')
        self.status = tk.StringVar(value='Waiting for image — start CenterPose with show_axes:=true')
        ttk.Label(self, textvariable=self.status, wraplength=800).pack(anchor='w', pady=(3, 5))
        self.canvas = tk.Canvas(self, background='#15202d', highlightthickness=0, height=240)
        self.canvas.pack(fill='both', expand=True)
        self._image_item = self.canvas.create_image(0, 0, anchor='center')
        self._notice = self.canvas.create_text(0, 0, text='Waiting for XYZ image',
                                               fill='#ffffff', font=('TkDefaultFont', 13),
                                               justify='center')
        self._notice_background = self.canvas.create_rectangle(0, 0, 0, 0, fill='#15202d', outline='')
        self.canvas.tag_lower(self._notice_background, self._notice)
        self.canvas.bind('<Configure>', self._position_items)
        self._photo = None
        self._last_key = None
        self._frame = None
        self._next_update = 0.0
        self.decoder = LatestImageDecoder()

    def _position_items(self, _event=None):
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        self.canvas.coords(self._image_item, width / 2, height / 2)
        self.canvas.coords(self._notice, width / 2, height / 2)
        self.canvas.itemconfigure(self._notice, width=max(100, width - 32))
        bounds = self.canvas.bbox(self._notice)
        if bounds:
            x1, y1, x2, y2 = bounds
            self.canvas.coords(self._notice_background, x1 - 12, y1 - 8, x2 + 12, y2 + 8)

    def _show_notice(self, text):
        state = 'normal' if text else 'hidden'
        self.canvas.itemconfigure(self._notice, text=text, state=state)
        self.canvas.itemconfigure(self._notice_background, state=state)
        self._position_items()

    def update_preview(self, latest_image):
        # All PhotoImage/widget operations stay on the Tk thread; limit display to 10 Hz.
        now = time.monotonic()
        if now < self._next_update:
            return
        self._next_update = now + 0.1
        if latest_image is None:
            return
        revision, message, received_at = latest_image
        size = (max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height()))
        key = (revision, size)
        if size[0] > 1 and size[1] > 1 and key != self._last_key:
            self.decoder.submit(key, bytes(message.data), received_at, size)
            self._last_key = key
        frame = self.decoder.take_result()
        # A resize can finish before a decode for the previous canvas size.
        if frame is not None and frame.key[1] == size:
            self._frame = frame
            if not frame.error:
                try:
                    self._photo = ImageTk.PhotoImage(frame.image, master=self.canvas)
                    self.canvas.itemconfigure(self._image_item, image=self._photo)
                except Exception as exc:
                    frame.error = str(exc)
            if frame.error:
                self.canvas.itemconfigure(self._image_item, image='')
                self._photo = None
        if self._frame is None:
            self.status.set('Receiving image — decoding…')
            return
        if self._frame.error:
            self.status.set(f'Image error: {self._frame.error}')
            self._show_notice('Image unavailable')
            return
        age = max(0.0, now - self._frame.received_at)
        stale = age >= 2.0
        self.status.set(f'{"STALE" if stale else "Receiving"} · displayed frame received {age:.1f} s ago '
                        '(local receipt time)')
        self._show_notice('STALE — waiting for a new image' if stale else '')

    def close(self):
        self.decoder.close()
        self._photo = None
