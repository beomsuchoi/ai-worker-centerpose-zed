"""Tk desktop client for arbitrary namespace Trigger services."""
import signal
import time
from tkinter import font as tkfont
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from .ros_adapter import TaskUiNode
from .state import TaskController
from .namespaces import normalize_namespace
from .image_preview import ImagePreview


class TaskUi:
    """Own root, node and executor. All ROS polling and widgets run on Tk thread."""

    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.controller = TaskController(node.command_clients, node.timeout_sec)
        self.executor = SingleThreadedExecutor(context=node.context)
        self.executor.add_node(node)
        self.closed = False
        self.stop_requested = False
        self.after_id = None
        self._log_revision = -1
        self._coordinates = None
        self._raw_display = None
        self._last_discovery = float('-inf')
        self._targets = ()
        self._advanced_open = False
        root.title('Task Console')
        root.geometry('1100x900')
        root.minsize(900, 680)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self._configure_style()
        root.configure(background='#eef2f6')
        # Keep a useful inspection pane even when advanced fields or long
        # messages make the form taller than the viewport.
        canvas = tk.Canvas(root, background='#eef2f6', highlightthickness=0)
        page_scroll = ttk.Scrollbar(root, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=page_scroll.set)
        page_scroll.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        panel = ttk.Frame(canvas, padding=(18, 10), style='Page.TFrame')
        window = canvas.create_window((0, 0), window=panel, anchor='nw')

        def resize_page(_event=None):
            canvas.itemconfigure(window, width=canvas.winfo_width(),
                                 height=max(canvas.winfo_height(), panel.winfo_reqheight()))
            canvas.configure(scrollregion=canvas.bbox('all'))

        canvas.bind('<Configure>', resize_page)
        panel.bind('<Configure>', resize_page)
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(5, weight=1, minsize=350)

        header = ttk.Frame(panel, style='Page.TFrame')
        header.grid(row=0, column=0, sticky='ew', pady=(0, 8))
        ttk.Label(header, text='Task Console', style='Title.TLabel').pack(side='left')
        ttk.Label(header, text='MANUAL OPERATIONS', style='Muted.TLabel').pack(side='right')

        target = ttk.Frame(panel, padding=10, style='Card.TFrame')
        target.grid(row=1, column=0, sticky='ew')
        target.columnconfigure(0, weight=1)
        ttk.Label(target, text='1  Select a task', style='Section.TLabel').grid(row=0, column=0, sticky='w')
        self.target_label = tk.StringVar()
        ttk.Label(target, textvariable=self.target_label, style='CardMuted.TLabel',
                  wraplength=780).grid(row=1, column=0, columnspan=4, sticky='w', pady=(3, 6))
        self.selected_target = tk.StringVar()
        self.target_dropdown = ttk.Combobox(target, textvariable=self.selected_target, state='readonly')
        self.target_dropdown.grid(row=2, column=0, sticky='ew', padx=(0, 10))
        self.target_dropdown.bind('<<ComboboxSelected>>', self._selection_changed)
        self.refresh_button = ttk.Button(target, text='Refresh', command=self.refresh_targets)
        self.refresh_button.grid(row=2, column=1, padx=(0, 8))
        self.connect_button = ttk.Button(target, text='Connect', command=self.connect_target)
        self.connect_button.grid(row=2, column=2)
        self.advanced_button = ttk.Button(target, text='Advanced ▸', command=self._toggle_advanced)
        self.advanced_button.grid(row=2, column=3, padx=(12, 0))
        self.discovery_status = tk.StringVar(value='Looking for task servers…')
        ttk.Label(target, textvariable=self.discovery_status, style='CardMuted.TLabel',
                  wraplength=780).grid(row=3, column=0, columnspan=4, sticky='w', pady=(8, 0))
        self.manual_frame = ttk.Frame(target, style='Card.TFrame')
        self.manual_frame.columnconfigure(1, weight=1)
        ttk.Label(self.manual_frame, text='Service prefix', style='CardMuted.TLabel').grid(row=0, column=0, padx=(0, 10))
        self.namespace = tk.StringVar(value=node.initial_target)
        self.namespace_entry = ttk.Entry(self.manual_frame, textvariable=self.namespace)
        self.namespace_entry.grid(row=0, column=1, sticky='ew', padx=(0, 10))
        self.apply_button = ttk.Button(self.manual_frame, text='Connect manually', command=self.apply_target)
        self.apply_button.grid(row=0, column=2)

        safety = ttk.Label(panel, text='SAFETY  •  Execute requests a start; it does not confirm completion. '
                           'Cancel requests cancellation; it is not an emergency stop. Closing this window does not stop motion.',
                           style='Safety.TLabel', padding=(10, 7), wraplength=980)
        safety.grid(row=2, column=0, sticky='ew', pady=8)
        safety.bind('<Configure>', lambda e: safety.configure(wraplength=max(200, e.width - 24)))

        action = ttk.Frame(panel, padding=10, style='Card.TFrame')
        action.grid(row=3, column=0, sticky='ew')
        action.columnconfigure(0, weight=1)
        ttk.Label(action, text='2  Capture and execute', style='Section.TLabel').grid(row=0, column=0, sticky='w')
        self.status_heading = tk.StringVar(value='Choose a task to begin')
        self.status_display = ttk.Label(action, textvariable=self.status_heading, style='Status.TLabel')
        self.status_display.grid(row=1, column=0, sticky='ew', pady=(7, 2))
        self.status = tk.StringVar()
        status_detail = ttk.Label(action, textvariable=self.status, style='CardMuted.TLabel', wraplength=820)
        status_detail.grid(row=2, column=0, sticky='ew', pady=(0, 4))
        status_detail.bind('<Configure>', lambda e: status_detail.configure(wraplength=max(200, e.width)))
        self.service_summary = tk.StringVar()
        ttk.Label(action, textvariable=self.service_summary, style='CardMuted.TLabel').grid(
            row=3, column=0, sticky='w')
        button_row = ttk.Frame(action, style='Card.TFrame')
        button_row.grid(row=4, column=0, sticky='ew', pady=(10, 0))
        self.buttons = {}
        for kind, label in [('capture', 'Capture coordinates'), ('execute', 'Pick & place'), ('cancel', 'Request cancel')]:
            button = ttk.Button(button_row, text=label, style='Cancel.TButton' if kind == 'cancel' else 'Primary.TButton',
                                command=lambda k=kind: self._submit(k))
            button.pack(side='left', padx=(0, 10))
            self.buttons[kind] = button
        self.ack_button = ttk.Button(button_row, text='Confirm motion ended', command=self._acknowledge)
        self.ack_button.pack(side='right')

        ttk.Label(panel, text='INSPECTION', style='Muted.TLabel').grid(row=4, column=0, sticky='w', pady=(8, 5))
        self.notebook = ttk.Notebook(panel, height=340)
        self.notebook.grid(row=5, column=0, sticky='nsew')
        table_frame, raw_frame, log_frame, details_frame = [ttk.Frame(self.notebook, padding=8) for _ in range(4)]
        for frame, label in [(table_frame, 'Coordinates'), (raw_frame, 'Raw capture'),
                             (log_frame, 'Request log'), (details_frame, 'Connection & safety')]:
            self.notebook.add(frame, text=label)
        ttk.Label(table_frame, text='Executes the full captured set. Frame and units are not supplied; precision is not guaranteed.',
                  wraplength=800).pack(anchor='w', pady=(0, 8))
        table_body = ttk.Frame(table_frame)
        table_body.pack(fill='both', expand=True)
        self.table = ttk.Treeview(table_body, columns=('number', 'x', 'y', 'z', 'yaw'),
                                  show='headings', selectmode='none', height=3)
        for key, label in [('number', 'Item'), ('x', 'X'), ('y', 'Y'), ('z', 'Z'), ('yaw', 'Yaw (reported deg)')]:
            self.table.heading(key, text=label)
            self.table.column(key, width=150, minwidth=65, anchor='center')
        table_scroll = ttk.Scrollbar(table_body, command=self.table.yview)
        self.table.configure(yscrollcommand=table_scroll.set)
        table_scroll.pack(side='right', fill='y')
        self.table.pack(fill='both', expand=True)
        self.raw_label = tk.StringVar()
        ttk.Label(raw_frame, textvariable=self.raw_label).pack(anchor='w', pady=(0, 8))
        self.raw_widget = self._text_area(raw_frame)
        self.log_widget = self._text_area(log_frame)
        self.availability = tk.StringVar()
        self.times = tk.StringVar()
        details = self._text_area(details_frame)
        self.details_widget = details
        self._details_display = None
        self.preview = ImagePreview(self.notebook, node.image_topic)
        self.notebook.add(self.preview, text='Live XYZ')
        self.notebook.select(self.preview)
        # A launch parameter is explicit configuration, never a discovery choice.
        if node.initial_target:
            self.apply_target()
        self.refresh_targets()
        self._render()
        self.after_id = root.after(20, self.tick)

    def _configure_style(self):
        families = set(tkfont.families(self.root))
        family = 'DejaVu Sans' if 'DejaVu Sans' in families else tkfont.nametofont('TkDefaultFont').actual('family')
        for name in ('TkDefaultFont', 'TkTextFont', 'TkMenuFont', 'TkHeadingFont'):
            tkfont.nametofont(name).configure(family=family, size=10)
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('.', font='TkDefaultFont', foreground='#243449', background='#f8fafc')
        style.configure('Page.TFrame', background='#eef2f6')
        style.configure('Card.TFrame', background='#ffffff')
        style.configure('Title.TLabel', background='#eef2f6', font=(family, 20, 'bold'), foreground='#152b45')
        style.configure('Muted.TLabel', background='#eef2f6', foreground='#586b80', font=(family, 9))
        style.configure('Section.TLabel', background='#ffffff', font=(family, 11, 'bold'))
        style.configure('CardMuted.TLabel', background='#ffffff', foreground='#526477')
        style.configure('Status.TLabel', background='#ffffff', foreground='#164b82', font=(family, 17, 'bold'))
        style.configure('Safety.TLabel', background='#fff3db', foreground='#6a4c18', font=(family, 9))
        style.configure('TButton', padding=(12, 9))
        style.configure('Primary.TButton', background='#1765b5', foreground='#ffffff', font=(family, 10, 'bold'))
        style.map('Primary.TButton', background=[('disabled', '#dce4ed'), ('pressed', '#114a87'), ('active', '#2479cb')],
                  foreground=[('disabled', '#68798b'), ('!disabled', '#ffffff')])
        style.configure('Cancel.TButton', background='#f5e6ce', foreground='#755019')
        style.map('Cancel.TButton', background=[('disabled', '#e8edf2'), ('active', '#efdab7')])
        style.configure('TCombobox', padding=7)
        style.configure('TEntry', padding=7)
        style.configure('TNotebook.Tab', padding=(14, 6))
        style.configure('Treeview', rowheight=29, background='#ffffff', fieldbackground='#ffffff')
        style.configure('Treeview.Heading', padding=7, font=(family, 10, 'bold'))

    @staticmethod
    def _text_area(parent):
        widget = tk.Text(parent, height=3, width=40, wrap='word', state='disabled',
                         font='TkTextFont', background='#ffffff', foreground='#243449',
                         relief='flat', padx=10, pady=8, highlightthickness=1, highlightbackground='#dce4ed')
        scroll = ttk.Scrollbar(parent, command=widget.yview)
        widget.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        widget.pack(fill='both', expand=True)
        return widget

    def _toggle_advanced(self):
        self._advanced_open = not self._advanced_open
        if self._advanced_open:
            self.manual_frame.grid(row=4, column=0, columnspan=4, sticky='ew', pady=(12, 0))
        else:
            self.manual_frame.grid_remove()
        self.advanced_button.configure(text='Advanced ▾' if self._advanced_open else 'Advanced ▸')

    def refresh_targets(self):
        """Read graph only, at most once a second; never change the connection."""
        now = time.monotonic()
        if self.closed or now - self._last_discovery < 1.0:
            return False
        self._last_discovery = now
        try:
            targets = self.node.discover_targets()
            if not isinstance(targets, (list, tuple)) or any(
                    not isinstance(t, str) or not t or normalize_namespace(t) != t for t in targets):
                raise ValueError('Discovery returned invalid service prefixes')
            self._targets = tuple(sorted(set(targets)))
            self.target_dropdown.configure(values=self._targets)
            self.discovery_status.set(f'{len(self._targets)} task server(s) found. Select a task, then Connect.' if self._targets
                                      else 'No tasks found. Start a task server, then Refresh.')
        except Exception as exc:
            self.discovery_status.set(f'Discovery unavailable: {exc}. Refresh to retry.')
        self._render()
        return True

    def select_target(self, target):
        """Select a discovered prefix without connecting or clearing capture."""
        if not self.controller.can_change_target or target not in self._targets:
            return False
        self.selected_target.set(target)
        self._render()
        return True

    def _selection_changed(self, _event=None):
        self._render()

    def connect_target(self):
        """Explicitly connect the selected discovered target; no service call."""
        if not self.controller.can_change_target or self.selected_target.get() not in self._targets:
            return False
        self.namespace.set(self.selected_target.get())
        return self.apply_target()

    def apply_target(self):
        if not self.controller.can_change_target:
            self.controller.status = 'Target locked: unresolved request, unconfirmed motion, or recovery required.'
            self._render()
            return False
        try:
            clients = self.node.set_target(self.namespace.get())
            self.controller.set_target(self.node.target, clients)
            self.namespace.set(self.node.target)
        except Exception as exc:
            if not isinstance(exc, ValueError):
                self.controller.invalidate()
                self.controller.uncertain = self.controller.hold = True
            self.controller.status = f'Connection error: {exc}'
            self.controller.log(self.controller.status)
            self._render()
            return False
        self._render()
        return True

    def _submit(self, kind):
        self.controller.submit(kind)
        self._render()

    def _acknowledge(self):
        self.controller.acknowledge()
        self._render()

    def _render(self):
        controller = self.controller
        if controller.uncertain:
            heading = 'External recovery required'
        elif controller.pending:
            heading = 'Request timed out — unresolved' if any(p.timed_out for p in controller.pending.values()) else 'Waiting for server response'
        elif controller.hold:
            heading = 'Confirm motion has ended'
        elif controller.capture_valid:
            heading = 'Capture ready for execution'
        elif controller.can_capture:
            heading = 'Ready to capture'
        elif controller.target:
            heading = 'Waiting for task services'
        else:
            heading = 'Choose a task to begin'
        self.status_heading.set(heading)
        self.status.set(controller.status)
        self.service_summary.set('Services: ' + '  •  '.join(
            f'{kind.capitalize()} {"available" if controller.available.get(kind, False) else "unavailable"}'
            for kind in ('capture', 'execute', 'cancel')))
        self.target_label.set(f'Active task: {controller.target or "None"}  •  Request timeout: {self.node.timeout_sec:g} s')
        self.availability.set('Service discovery does not establish robot readiness.\n' + ('\n'.join(
            f'{self.node.resolved_names.get(kind, kind)}: {"available" if ready else "unavailable"}'
            for kind, ready in controller.available.items()) or 'Connect a target to inspect services.'))
        edit_state = 'normal' if controller.can_change_target else 'disabled'
        self.apply_button.configure(state=edit_state)
        self.namespace_entry.configure(state=edit_state)
        self.advanced_button.configure(state=edit_state)
        self.target_dropdown.configure(state='readonly' if controller.can_change_target else 'disabled')
        self.connect_button.configure(state='normal' if controller.can_change_target and self.selected_target.get() in self._targets else 'disabled')
        for kind, button in self.buttons.items():
            button.configure(state='normal' if getattr(controller, f'can_{kind}') else 'disabled')
        self.ack_button.configure(state='normal' if controller.can_acknowledge else 'disabled')
        self.times.set(f'Local capture request: {controller.capture_request_time}\n'
                       f'Local capture response: {controller.capture_response_time} (not sensor timestamps)')
        self.raw_label.set('Valid capture response — an empty response can still indicate success.' if controller.capture_valid
                           else 'No valid capture. Any response below is not authorization to execute.')
        pending = ', '.join(kind + (' (timed out, unresolved)' if p.timed_out else ' (pending)')
                            for kind, p in controller.pending.items()) or 'None'
        details = ('Status: ' + controller.status + '\n\n' + self.availability.get() + '\n\n' + self.times.get() + '\n\nUnresolved requests: ' + pending +
                   '\n\nRobot state is not observed by this UI. Use this GUI as the only service client. '
                   'A cancel sent while execute is pending may be superseded by the delayed execute. '
                   'Confirm motion ended records your observation only and sends no robot command. '
                   'Unresolved requests cannot be cleared by user confirmation. If a response never arrives, '
                   'verify and recover the system externally. Closing the UI sends no cancel or stop request.')
        if details != self._details_display:
            self.details_widget.configure(state='normal')
            self.details_widget.delete('1.0', 'end')
            self.details_widget.insert('end', details)
            self.details_widget.configure(state='disabled')
            self._details_display = details
        if controller.raw_capture != self._raw_display:
            self.raw_widget.configure(state='normal')
            self.raw_widget.delete('1.0', 'end')
            self.raw_widget.insert('end', controller.raw_capture)
            self.raw_widget.configure(state='disabled')
            self._raw_display = controller.raw_capture
        if controller.coordinates != self._coordinates:
            self.table.delete(*self.table.get_children())
            for index, point in enumerate(controller.coordinates, 1):
                self.table.insert('', 'end', values=(index, *(str(value) if value is not None else '—' for value in point)))
            self._coordinates = controller.coordinates
        if controller.log_revision != self._log_revision:
            self.log_widget.configure(state='normal')
            self.log_widget.delete('1.0', 'end')
            self.log_widget.insert('end', '\n'.join(controller.logs))
            self.log_widget.see('end')
            self.log_widget.configure(state='disabled')
            self._log_revision = controller.log_revision

    def tick(self):
        if self.closed:
            return
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        if self.stop_requested or not rclpy.ok(context=self.node.context):
            self.close()
            return
        try:
            self.executor.spin_once(timeout_sec=0)
            self.controller.poll()
        except Exception as exc:
            self.controller.invalidate()
            self.controller.hold = self.controller.uncertain = True
            self.controller.status = 'ROS processing error — external recovery required'
            self.controller.log(f'ROS ERROR {exc!r}')
        self.refresh_targets()
        self._render()
        if self.notebook.select() == str(self.preview):
            self.preview.update_preview(self.node.latest_image)
        self.after_id = self.root.after(20, self.tick)

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        self.controller.close()
        self.preview.close()
        self.executor.remove_node(self.node)
        self.executor.shutdown(timeout_sec=0)
        self.node.destroy_node()
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = root = app = None
    previous_sigint = signal.getsignal(signal.SIGINT)
    try:
        node = TaskUiNode()
        root = tk.Tk()
        app = TaskUi(root, node)

        def request_close(_signum, _frame):
            app.stop_requested = True

        signal.signal(signal.SIGINT, request_close)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, previous_sigint)
        if app is not None:
            app.close()
        else:
            if root is not None:
                root.destroy()
            if node is not None:
                node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
