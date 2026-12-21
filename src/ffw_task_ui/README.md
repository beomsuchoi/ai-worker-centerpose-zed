# Task Control (`ffw_task_ui`)

An independent ROS 2 Jazzy desktop client for manually calling `std_srvs/srv/Trigger`
services. The English interface uses Tkinter, with no additional GUI framework.
The launch file starts **only the UI**, not cameras, perception, task servers or robot controllers.

## YOPO multi-object preview

The default `pose_backend:=centerpose` keeps the existing task client. With the YOPO depth stream running, start the synchronized camera preview in a shell with the UI package installed.

```bash
ros2 launch ffw_task_ui task_ui.launch.py pose_backend:=yopo
```

The YOPO view matches JPEGs from `/yopo/image_depth_visualized/compressed` to `/yopo/depth_status` by frame and timestamp. It displays all bottle, box and can instances. **Capture coordinates** freezes the displayed image and rows. Select one depth-verified row to inspect its camera-frame position. Orange rows are uncorrected. **Resume live** clears the selection. The table shows short-lived track IDs when stabilization is enabled. A capture retains the IDs of that frame. The isolated preview uses the same topic suffixes under `/yopo_test_view/`. This preview has no motion clients. The original Trigger controls remain in the CenterPose mode.

To launch perception and this preview together in the Isaac ROS container, see the [YOPO instructions](../ffw_yopo/README.md).

## Start

Build inside the environment where the UI runs. Do not reuse a host's absolute
symlinks inside a container with different paths.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/robit/ai-worker_ws
colcon build --packages-select ffw_task_ui --symlink-install
source install/local_setup.bash
ros2 launch ffw_task_ui task_ui.launch.py
```

For the existing Isaac ROS container and its separate build directory:

```bash
cd /workspaces/isaac_ros-dev
source /opt/ros/jazzy/setup.bash
colcon --log-base log_task_ui build \
  --base-paths src/ffw_task_ui --packages-select ffw_task_ui \
  --build-base build_task_ui --install-base install_task_ui --symlink-install
source install_task_ui/local_setup.bash
ros2 launch ffw_task_ui task_ui.launch.py
```

Dependencies: ROS Jazzy `rclpy`, `std_srvs`, `sensor_msgs`, `launch`, `launch_ros`,
`python3-tk`, `python3-pil`, and `python3-pil.imagetk`.
Tests also use `python3-pytest`. If missing, install them through your environment's
normal package management. English UI text does not require Korean fonts.

## Choose a task

Start the existing task server separately. The UI reads the ROS service graph and
lists prefixes exposing all three services with type `std_srvs/srv/Trigger`:

- `<target>/capture`
- `<target>/execute`
- `<target>/cancel`

Select a discovered task and connect. Refresh rescans the graph; discovery never
calls a robot service or automatically switches the active task. No object-specific
list or naming convention is required. With no servers, the UI remains disconnected.
The advanced manual connection remains available for an offline or custom target.
Names are normalized to absolute paths; invalid names are explained in the UI.

A launch argument can select the initial target:

```bash
ros2 launch ffw_task_ui task_ui.launch.py target_namespace:=/centerpose_bottle
ros2 launch ffw_task_ui task_ui.launch.py target_namespace:=/centerpose_box
ros2 launch ffw_task_ui task_ui.launch.py target_namespace:=/cell/custom_task request_timeout_sec:=5.0
```

`target_namespace` defaults to empty and `request_timeout_sec` to 5 seconds.
These are startup parameters; change the active target with the UI afterwards.
Target changes clear the capture and are blocked while a request is unresolved,
robot motion is unconfirmed, or the outcome is uncertain. Service discovery does
not establish robot readiness. Actual resolved service paths are available in details.

## Live XYZ image

The **Live XYZ** tab opens by default. It subscribes to
`/centerpose/image_axes/compressed` (`sensor_msgs/msg/CompressedImage`) and displays
the existing CenterPose overlay: object X is red, Y is green, and Z is blue.
Start the `zedm_centerpose_eval/launch/zedm_centerpose.launch.py` pipeline separately
with `show_axes:=true` so its `axes_overlay.py` publishes this image. The UI does
not start perception or draw/recompute axes. No task connection or capture is needed
to view the stream.

To use a different JPEG/PNG compressed image topic:

```bash
ros2 launch ffw_task_ui task_ui.launch.py image_topic:=/centerpose/image_axes/compressed
```

The topic is shown in the tab and does not change with the selected task. The live
image is not synchronized with the saved capture coordinates. The displayed age
uses local monotonic receipt time, not sensor time or end-to-end latency. After
two seconds without a fresh displayed frame, the image is visibly marked **STALE**.
Missing and malformed images are reported in the preview without locking task controls.

Images use best-effort, volatile QoS with depth 1 (compatible with best-effort or
reliable publishers). Only the newest message is retained. Decoding runs on a worker
thread with a single replaceable pending image; Tk updates are limited to 10 Hz and
preserve aspect ratio and RGB colors. Decoding pauses when another tab is selected.
The upstream image topic must be reachable through the same ROS/Zenoh environment
as the UI; a task service connection alone does not establish image connectivity.

## Manual workflow

1. **Capture** calls the server once and saves its response locally for inspection.
   The server owns the captured data; the UI does not compute, transform or resend coordinates.
2. **Pick & place** submits one execution request for the server's **entire captured set**.
   A new successful capture is required. Each capture is consumed on submission,
   including when the request is rejected or times out.
3. After observing that robot motion has ended, use the operator confirmation button.
   It only records your confirmation; it sends no command and does not verify completion.
   The next execution requires a new capture.

**Cancel** remains available while capture or execution responses are pending.
It requests cancellation, not an emergency stop. In the existing CenterPose backend,
a delayed execute request can clear an earlier cancellation event. An `idle` or
successful cancel response does not prove physical stoppage.

Execution acceptance is not completion. There is no completion interface in the
existing backend, so the UI does not invent motion stages or timer-based completion.
Timeout retains the unresolved future and locks further capture/execution/target changes.
Late responses never automatically unlock execution. No request is automatically retried.
If a request never resolves or a transport exception makes its outcome unknown,
externally verify the robot and resolve outstanding backend requests before restarting
this UI. Restarting the UI alone is not a safety confirmation.

## Responses and display

The optional parser supports `captured N arbitrary label: (x, y, z); ...`, with an
optional `, yaw=a deg` per item. Counts, complete syntax and finite values are validated.
Unsupported, malformed or empty messages remain accessible as raw responses.
A successful Trigger response is still a successful capture even without a coordinate table.

The generic interface provides no frame, units, sensor timestamp or precision guarantee.
The UI does not infer them. Known CenterPose XYZ values are calibrated grasp positions
in metres, in the backend's configured frame; check that configuration separately.
Displayed timestamps are local request/receipt times, not sensor capture times.
The raw response pane is independent of the bounded 400-entry event log.
Disconnecting, failed capture or cancellation invalidates prior capture eligibility.

Use one operator/client per task server. Other clients can change its capture queue
without this UI knowing. Closing the window or pressing Ctrl+C releases UI/ROS resources
without issuing a task command; an already submitted request may still run.

## Docker

Provide the container's existing display socket/authentication and `DISPLAY` settings.
The UI does not change X access, container permissions, ROS_DOMAIN_ID, RMW_IMPLEMENTATION,
or Zenoh configuration. It inherits the environment used for the backend connection.
Without a working display, Tk cannot open a window.

## Tests without a robot

Run from the workspace `src` directory. Pure tests need no ROS graph or display:

```bash
PYTHONPATH=ffw_task_ui python3 -m pytest -q ffw_task_ui/test/test_pure.py ffw_task_ui/test/test_image_preview.py
```

The opt-in integration test creates UUID-scoped mock Trigger servers. Use an unused
isolated domain, localhost discovery and a working display, never a production backend:

```bash
source /opt/ros/jazzy/setup.bash
FFW_TASK_UI_INTEGRATION=1 ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1 \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp DISPLAY=:0 \
  PYTHONPATH="ffw_task_ui${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m pytest -q -s ffw_task_ui/test
```

These environment overrides apply only to the test process, not normal UI operation.
Mocks live in `test/support/mock_server.py` and are not launched by the production UI.
