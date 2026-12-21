"""All-class YOPO view. This mode has no task clients or motion publishers."""
from dataclasses import dataclass
import json
import math
import signal
import time
import tkinter as tk
from tkinter import ttk

from PIL import ImageTk
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .image_preview import LatestImageDecoder


LABELS = ('bottle', 'box', 'can')
MAX_AGE = 0.8


@dataclass(frozen=True)
class Scene:
    stamp: int
    frame: str
    received: float
    jpeg: bytes
    objects: list

    def fresh(self, now_ns):
        return (0 <= now_ns - self.stamp <= MAX_AGE * 1e9
                and time.monotonic() - self.received <= MAX_AGE)


class SceneBuffer:
    """Pair status with JPEGs in either arrival order, even across skipped frames."""
    def __init__(self):
        self.images = {}
        self.rows = {}
        self.latest = None

    def put_image(self, msg):
        stamp = msg.header.stamp
        key = (stamp.sec * 10**9 + stamp.nanosec, msg.header.frame_id)
        self.images[key] = (time.monotonic(), bytes(msg.data))
        self._pair(key)

    def put_status(self, data):
        status = json.loads(data)
        key = (int(status['stamp_ns']), status['frame_id'])
        rows = status['objects']
        if not isinstance(rows, list):
            raise ValueError('Expected a list of objects')
        for n, row in enumerate(rows, 1):
            if (row['index'] != n or row['label'] not in LABELS
                    or not isinstance(row['accepted'], bool)
                    or not isinstance(row['reason'], str)
                    or not 0 <= row['score'] <= 1
                    or len(row['xyz_m']) != 3 or len(row['rpy_deg']) != 3
                    or not all(math.isfinite(x) for x in row['xyz_m'] + row['rpy_deg'])
                    or row['xyz_m'][2] <= 0):
                raise ValueError('Invalid YOPO object metadata')
        self.rows[key] = rows
        self._pair(key)

    def _pair(self, key):
        if key in self.images and key in self.rows:
            received, data = self.images.pop(key)
            rows = self.rows.pop(key)
            if key[1] and (self.latest is None or key[0] > self.latest.stamp):
                self.latest = Scene(*key, received, data, rows)
        for cache in (self.images, self.rows):
            while len(cache) > 6:
                cache.pop(next(iter(cache)))


class PreviewNode(Node):
    def __init__(self, **kwargs):
        super().__init__('yopo_task_preview', **kwargs)
        self.buffer = SceneBuffer()
        topic = self.declare_parameter('image_topic', '/yopo/image_depth_visualized/compressed').value
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, topic, self.buffer.put_image, qos)
        self.create_subscription(String, '/yopo/depth_status', self._status, qos)

    def _status(self, msg):
        try:
            self.buffer.put_status(msg.data)
        except (KeyError, ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(f'Invalid YOPO status: {exc}', throttle_duration_sec=5.)


class YopoPreview:
    """Freeze the displayed scene, never a newer arrival, before row selection."""
    def __init__(self, root, node):
        self.root, self.node = root, node
        self.shown = self.photo = None
        self.captured = False
        self.stop_requested = False
        self.closed = False
        self.pending = {}
        self.submitted = None
        self.selected = None
        self.after_id = None
        root.title('Task Console | YOPO')
        root.geometry('1160x940')
        root.minsize(840, 600)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.configure(bg='#eef2f6')
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('Treeview', rowheight=25, font=('DejaVu Sans', 10))
        style.configure('Treeview.Heading', font=('DejaVu Sans', 10, 'bold'))
        style.configure('TButton', padding=(14, 9))
        bar = tk.Frame(root, background='#162637', padx=18, pady=12)
        bar.pack(fill='x')
        tk.Label(bar, text='YOPO   /   Task Console', font=('DejaVu Sans', 16, 'bold'),
                 bg='#162637', fg='white').pack(side='left')
        self.count = tk.StringVar(value='Waiting for ZED Mini')
        tk.Label(bar, textvariable=self.count, bg='#162637', fg='#b2eee8',
                 font=('DejaVu Sans', 11, 'bold')).pack(side='right')
        footer = tk.Frame(root, bg='#eef2f6', padx=16, pady=10)
        footer.pack(side='bottom', fill='x')
        self.button = ttk.Button(footer, text='Capture coordinates', command=self.toggle,
                                 state='disabled')
        self.button.pack(side='right')
        self.state = tk.StringVar(value='Waiting for synchronized image and coordinates')
        self.info = tk.StringVar(value='Camera coordinates in metres   •   Preview only   •   Motion disabled')
        for variable, color in ((self.state, '#14374c'), (self.info, '#425b71')):
            tk.Label(footer, textvariable=variable, bg='#eef2f6', fg=color,
                     font=('DejaVu Sans', 10), anchor='w').pack(fill='x')
        body = ttk.Frame(root)
        body.pack(side='bottom', fill='x', padx=16)
        columns = ('ID', 'Class', 'Score', 'X (m)', 'Y (m)', 'Z (m)', 'Roll °', 'Pitch °', 'Yaw °', 'Depth')
        self.table = ttk.Treeview(body, columns=columns, show='headings', height=6, selectmode='none')
        for c, width in zip(columns, (45, 90, 70, 80, 80, 80, 70, 70, 70, 165)):
            self.table.heading(c, text=c)
            self.table.column(c, width=width, minwidth=36, anchor='center')
        scroll = ttk.Scrollbar(body, command=self.table.yview)
        scroll.pack(side='right', fill='y')
        self.table.configure(yscrollcommand=scroll.set)
        self.table.pack(fill='both', expand=True)
        self.table.tag_configure('raw', foreground='#a4480c', background='#fff6e9')
        self.table.bind('<<TreeviewSelect>>', self.select)
        self.canvas = tk.Canvas(root, bg='#101c28', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, padx=16, pady=10)
        self.img = self.canvas.create_image(0, 0, anchor='center')
        self.decoder = LatestImageDecoder()
        self.after_id = root.after(20, self.tick)

    def show(self, scene, photo):
        self.shown, self.photo = scene, photo
        self.canvas.itemconfigure(self.img, image=photo)
        rows = scene.objects
        counts = [sum(o['label'] == label for o in rows) for label in LABELS]
        self.count.set('     '.join(f'{label.title()}  {n}' for label, n in zip(LABELS, counts)))
        keep = set()
        for row in rows:
            item = str(row['index'])
            keep.add(item)
            values = (str(row.get('track_id') or item), row['label'], f"{row['score']:.2f}",
                      *(f'{x:+.3f}' for x in row['xyz_m']),
                      *(f'{a:+.1f}' for a in row['rpy_deg']),
                      row['reason'] if row['accepted'] else 'RGB / ' + row['reason'])
            attrs = dict(values=values, tags=() if row['accepted'] else ('raw',))
            if self.table.exists(item):
                self.table.item(item, **attrs)
            else:
                self.table.insert('', 'end', iid=item, **attrs)
        for item in self.table.get_children():
            if item not in keep:
                self.table.delete(item)
        accepted = sum(o['accepted'] for o in rows)
        self.state.set(f'LIVE    {len(rows)} detected    •    {accepted} depth-verified    •    {scene.frame}')
        self.info.set('Capture to select one object. Orange rows have RGB only. Motion disabled.')
        self.button.configure(state='normal' if accepted else 'disabled')

    def toggle(self):
        if self.captured:
            self.captured = False
            self.selected = self.shown = self.submitted = None
            self.table.selection_remove(*self.table.selection())
            self.table.configure(selectmode='none')
            self.clear()
            return
        if not self.shown or not self.shown.fresh(self.node.get_clock().now().nanoseconds):
            self.clear()
            return
        if not any(row['accepted'] for row in self.shown.objects):
            return
        self.captured = True
        self.button.configure(text='Resume live')
        self.table.configure(selectmode='browse')
        self.table.yview_moveto(0)
        self.state.set('CAPTURED    Select a depth-verified object in the table.')
        self.info.set(f'Frame {self.shown.stamp}    •    Camera coordinates only    •    Motion disabled')

    def select(self, _event=None):
        if not self.captured or not self.table.selection():
            return
        obj = self.shown.objects[int(self.table.selection()[0]) - 1]
        if not obj['accepted']:
            self.selected = None
            self.table.selection_remove(*self.table.selection())
            self.state.set('RGB only. Choose a depth-verified object.')
            return
        self.selected = obj
        x, y, z = obj['xyz_m']
        self.state.set(f"CAPTURED    {obj.get('track_id') or obj['index']}  {obj['label'].upper()}    "
                       f"X {x:+.3f} m     Y {y:+.3f} m     Z {z:+.3f} m")

    def clear(self):
        self.shown = self.photo = self.selected = None
        self.canvas.itemconfigure(self.img, image='')
        self.table.delete(*self.table.get_children())
        self.count.set('Waiting for ZED Mini')
        self.state.set('Waiting for a fresh image and matching coordinates')
        self.info.set('No target selected. Motion disabled.')
        self.button.configure(text='Capture coordinates', state='disabled')

    def tick(self):
        self.after_id = None
        if self.stop_requested or not rclpy.ok(context=self.node.context):
            self.close()
            return
        # Drain both status and image callbacks without blocking Tk.
        try:
            for _ in range(4):
                self.node.executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            self.close()
            return
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        self.canvas.coords(self.img, w // 2, h // 2)
        if not self.captured:
            now = self.node.get_clock().now().nanoseconds
            result = self.decoder.take_result()
            if result is not None:
                scene = self.pending.pop(result.key, None)
                if scene and scene.fresh(now) and result.image is not None:
                    self.show(scene, ImageTk.PhotoImage(result.image))
            if self.shown and not self.shown.fresh(now):
                self.clear()
            scene = self.node.buffer.latest
            if scene and scene.fresh(now) and min(w, h) > 1:
                key = (scene.stamp, w, h)
                if key != self.submitted:
                    self.submitted = key
                    self.pending[key] = scene
                    while len(self.pending) > 4:
                        self.pending.pop(next(iter(self.pending)))
                    self.decoder.submit(key, scene.jpeg, scene.received, (w, h))
        self.after_id = self.root.after(20, self.tick)

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
        self.decoder.close()
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = PreviewNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    app = None
    try:
        app = YopoPreview(tk.Tk(), node)

        def stop(_signal, _frame):
            app.stop_requested = True

        signal.signal(signal.SIGINT, stop)
        app.root.mainloop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if app:
            app.close()
        executor.shutdown(timeout_sec=0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
