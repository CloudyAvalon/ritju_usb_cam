# Multi-camera (front/left/right) composable containers

`camera.launch.py` starts every camera listed in the `CAMERAS` environment
variable (front/left/right on the robot).  The back-camera launches
(`rgb_camera_back_640x480.launch.py`, `rgb_camera_back_1280x1024.launch.py`)
use the same `image_record.yaml` (entry `rgb_camera_back`) and the same
fusion/independent rules described below.  The container/component/recording
builder is shared through `launch/fused_camera_container.py`; the back launches
only pass their resolution default parameter file.  Each camera now gets its own
`component_container_mt` instead of a standalone `Node`, so the camera and its
recorder (`cpp_video_stream::ImageStreamNode`) share one process, one launch
entry and one respawn policy — the same layout as the back camera
(see [back_camera_container.md](back_camera_container.md)).

| item | value |
|---|---|
| container name | `fused_usbcam_<camera suffix>` (e.g. `fused_usbcam_front`) |
| camera component | `usb_cam::UsbCamNode`, name = `fused_rgb_cam_<camera suffix>` (e.g. `fused_rgb_cam_front`) |
| recorder component | `cpp_video_stream::ImageStreamNode`, name = `fused_img_stream_<camera suffix>` (e.g. `fused_img_stream_front`) |
| respawn | `respawn=True, respawn_delay=10` |
| component loading | empty description list + `OnProcessStart` → `LoadComposableNodes` |

The containers start with an empty `composable_node_descriptions` list and load
their components from an `OnProcessStart` handler that rebuilds the
`ComposableNode` objects on every start.

The node-name suffix is the camera identity with the `rgb_camera_` prefix
removed (`rgb_camera_front` → `front`).  Topic names and `image_record.yaml`
keys keep using the full camera name (`rgb_camera_front`, `/rgb_camera_front/...`).  `launch_ros` keeps remappings in a
generator, so reusing the descriptions after a respawn would silently drop the
topic remappings (the back-camera launches use the same fix).

## Component selection

The same environment variable as the back camera is used:

```bash
USB_CAM_CONTAINER_COMPONENTS=camera            # camera only (no recording)
USB_CAM_CONTAINER_COMPONENTS=camera+stream     # camera + recorder (default)
```

- default is the shared `camera+stream+apriltag`; `apriltag` is not available in
  this launch, so it is **ignored with a warning** (a global robot environment
  must not break the front/left/right group);
- `camera` is mandatory, unknown tokens fail the launch;
- when `stream` is selected, `cpp_video_stream` must be installed: the launch
  fails with an actionable message otherwise.  There is no silent fallback.

## Launch arguments

`camera.launch.py` exposes the same optional launch arguments as the
back-camera launches (all default to empty = no override):

| argument | effect when non-empty |
|---|---|
| `usb_cam_params_file` | use this camera parameter file for **every** camera (single-camera debugging only) |
| `usb_cam_image_width` | `image_width` parameter override for every camera |
| `usb_cam_image_height` | `image_height` parameter override for every camera |
| `usb_cam_framerate` | `framerate` parameter override for every camera |

The `usb_cam_` prefix is required because ROS 2 launch configurations are
global (not scoped per included launch file): a generic `params_file` argument
would pick up the value set by sibling launches in the bringup file and every
camera would load an unrelated parameter file.

## Recording parameters (`image_record.yaml`)

`config/image_record.yaml` describes one recorder per camera.  The launch uses
`/map/config/usb_cam/image_record.yaml` (same directory as the camera parameter
files) and **seeds it from the package default on first start**: when the file
does not exist it is copied there, so every robot has a persistent, editable
copy.  If `/map` is missing or read-only the package default is used with a
warning (`[usb_cam] WARNING: cannot seed ...`).

```yaml
/**:
    ros__parameters:
      recorders:
        - name: rgb_camera_front
          record_topic: rgb_camera_front/compressed
          stream_name: camera1
          stream_enable_topic: camera1/stream_enable
          video_dir: /data/camera1/videos_cpp
        - name: rgb_camera_left
          record_topic: rgb_camera_left/compressed
          stream_name: camera4
          stream_enable_topic: rgb_camera_left/stream_enable
          video_dir: /data/camera_left/videos_cpp
          video_width: 424
          video_height: 240
```

| yaml field | required | meaning / default |
|---|---|---|
| `name` | yes | must match the `CAMERAS` entry name **exactly** (the deployment uses `rgb_camera_front` / `rgb_camera_left` / `rgb_camera_right`) |
| `record_topic` | yes | recorder input; decides fused vs independent startup (see below) |
| `stream_name` | yes | recording identity (`stream_name` parameter) |
| `stream_enable_topic` | yes | recording enable service/topic (`stream_enable_topic`) |
| `video_dir` | yes | output directory (`video_dir`) |
| `video_width` / `video_height` | no | default: the camera's `image_width`/`image_height` |
| `is_compressed_image` | no | default: `record_topic` ends with `/compressed` |
| `disk_usage_threshold` | no | default `99.5` |

The launch maps the YAML onto the flat parameters the component expects:

| YAML | component parameter |
|---|---|
| `record_topic` | `stream_topic` |
| `is_compressed_image` (or `/compressed` suffix) | `is_compressed_image` |
| `stream_name` | `stream_name` |
| `stream_enable_topic` | `stream_enable_topic` |
| `video_dir` | `video_dir` |
| `video_width`, `video_height` | `video_width`, `video_height` |
| `disk_usage_threshold` | `disk_usage_threshold` |

The stream identity is deliberately **not inferred** from the camera name: the
on-robot archive layout (`cameraN`, the back camera records as `camera3`) does
not have to match the camera name.

Record-related environment variables: `TZ` and `VIDEO_SAVE_DAYS` are passed
through when the deployment sets them; when absent the launch provides
`TZ=Asia/Shanghai` and `VIDEO_SAVE_DAYS=5.0` (only when `stream` is selected).
`PRODUCT_ID`, `RTMP_SERVER_ADDRESS` and `RTMP_VIDEO_SECRET` are read by
`cpp_video_stream` from the process environment and passed through unchanged.
`disk_usage_threshold` precedence: `image_record.yaml` entry value, else the
`DISK_USAGE_THRESHOLD` environment variable, else 85.0.

## Fusing or running the recorder separately

`record_topic` decides how the recorder for a camera is started.  Topics are
normalized to absolute names (a missing leading `/` is added), so the check and
the subscription are namespace-independent.

| `record_topic` | condition | result |
|---|---|---|
| `/rgb_camera_front/image_raw` | camera `pub_raw=true` | **fused**: component in the camera container |
| `/rgb_camera_front/compressed` | `pub_compressed=true` and `pixel_format=mjpeg2rgb` | **fused** |
| `/rgb_camera_front/compressed` | `pub_compressed=false` (or non-`mjpeg2rgb`) | configuration error, launch fails |
| any other topic under the camera prefix | camera does not publish it | configuration error, launch fails |
| topic under another prefix, e.g. `/aurora_left/rgb/image_raw` | produced elsewhere | **independent** recorder process |

A fused recorder is the `cpp_video_stream::ImageStreamNode` component inside
`fused_usbcam_<camera suffix>`.  An independent recorder is a
standalone `image_stream_node` process (same node name, `respawn=True,
respawn_delay=60`) started by the same launch file: it is not part of the camera
container, so a camera restart does not restart it (and vice versa).

Example error for the `pub_compressed` case:

```text
RuntimeError: record_topic '/rgb_camera_front/compressed' is the compressed image
topic of camera 'rgb_camera_front', but /map/config/usb_cam/front.yaml sets
pub_compressed=false. Enable pub_compressed or change record_topic.
```

## Fail-fast behaviour

The launch stops with a `RuntimeError` when:

- `USB_CAM_CONTAINER_COMPONENTS` contains `stream` but `cpp_video_stream` is not
  installed;
- the recording YAML is missing or unreadable (and cannot be seeded);
- a camera in `CAMERAS` has no recorder entry with the same `name`;
- a required field is missing/empty, or a value has the wrong type;
- two recorders share the same `name`;
- `record_topic` is a camera topic the camera disables, or another topic under
  the camera's own prefix that the camera never publishes.

The startup log prints the resolved recording configuration, which makes a
deployment/archive mismatch visible:

```text
[usb_cam] container components: camera+stream
[usb_cam] rgb_camera_front remappings: [('image_raw', 'rgb_camera_front/image_raw'), ...]
[usb_cam] seeded /map/config/usb_cam/image_record.yaml from /home/.../share/usb_cam/config/image_record.yaml
[usb_cam] recording configuration: /map/config/usb_cam/image_record.yaml
[usb_cam] rgb_camera_front: mode=fused record_topic=/rgb_camera_front/compressed compressed=True stream=camera1 topic=/camera1/stream_enable dir=/data/camera1/videos_cpp
[usb_cam] rgb_camera_left: mode=independent record_topic=/aurora_left/rgb/image_raw compressed=False stream=camera4 ...
```

## Trade-off

A camera failure terminates the whole container, so the recorder of that same
camera restarts with it (about 10 s).  Other cameras keep running in their own
containers; this is the reason for one container per camera instead of one
container for all cameras.

## Testing

Without the recording package the camera-only path can still be started:

```bash
USB_CAM_CONTAINER_COMPONENTS=camera \
CAMERAS='[{"name":"rgb_camera_front","config_file":"front.yaml"}]' \
ros2 launch usb_cam camera.launch.py
```

With the package installed, `camera+stream` starts the recorder inside the same
container and uses the parameters resolved from `image_record.yaml`.
