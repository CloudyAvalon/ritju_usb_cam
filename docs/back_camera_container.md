# Back-camera composable container: component selection

`rgb_camera_back_640x480.launch.py` and `rgb_camera_back_1280x1024.launch.py`
start one `component_container_mt` named `fused_usbcam_back`.
Both files are thin wrappers around `launch/back_camera_container.py`
(`generate_back_camera_launch`) and only pass the default parameter file
(`back_640x480.yaml` / `back_1280x1024.yaml`); the container, component
loading, recording parameters and fusion rules live in the shared
`launch/fused_camera_container.py` (also used by `camera.launch.py`).

All launch arguments (`usb_cam_params_file`, `usb_cam_image_width`,
`usb_cam_image_height`, `usb_cam_framerate`) default to empty: an empty
`usb_cam_params_file` falls back to the wrapper's resolution default, and empty
geometry/framerate values are taken from the parameter file.  Non-empty values
override the parameter file.  The `usb_cam_` prefix is required because ROS 2
launch configurations are global: generic names such as `params_file` are
already set by sibling launches in the bringup file and would leak into this
launch.
Besides `usb_cam::UsbCamNode` it can host two optional nodes:

| component | node | provided by |
|---|---|---|
| `camera` (mandatory) | `fused_rgb_cam_back` | `usb_cam` |
| `stream` (optional) | `fused_img_stream_back` | `cpp_video_stream` |
| `apriltag` (optional) | `apriltag_double_node` | `apriltag_ros` |

The mix is selected by the environment variable
**`USB_CAM_CONTAINER_COMPONENTS`**:

| value | started nodes |
|---|---|
| `camera` | usb_cam only |
| `camera+stream` | usb_cam + cpp_video_stream |
| `camera+stream+apriltag` | all three (**default**, previous behaviour) |

`+` or `,` may separate tokens; `usb_cam`, `cpp_stream`, `image_stream`,
`cpp_video_stream` and `apriltag_ros` are accepted as aliases.
`camera` is mandatory; an empty/unknown value makes the launch fail with a
`ValueError` that lists the accepted tokens (fail fast instead of silently
starting a partial camera stack).

## Usage

`rgb_camera_manager` spawns these launches, so the variable is read from the
container environment:

```yaml
services:
  deep_learning:
    environment:
      - USB_CAM_CONTAINER_COMPONENTS=camera+stream
```

or, for a one-off run:

```bash
USB_CAM_CONTAINER_COMPONENTS=camera \
  ros2 launch usb_cam rgb_camera_back_640x480.launch.py
```

The launch prints the selected mix at startup:

```
[usb_cam] container components: camera+stream
[usb_cam] rgb_camera_back remappings: [('image_raw', 'rgb_camera_back/image_raw'), ...]
```

## Recording parameters (`image_record.yaml`)

The back camera's recorder parameters now come from the same
`image_record.yaml` as the front/left/right cameras, keyed by the camera name
`rgb_camera_back`.  The file is `/map/config/usb_cam/image_record.yaml`,
seeded from the package default on first start (see
[multi_camera_container.md](multi_camera_container.md) for the seeding rules):

```yaml
        - name: rgb_camera_back
          record_topic: /rgb_camera_back/image_raw
          stream_name: camera3
          stream_enable_topic: /camera3/stream_enable
          video_dir: /video_data/camera3/videos_cpp
          video_width: 640
          video_height: 480
```

- `record_topic` is `rgb_camera_back/image_raw` (raw); both launches force
  `pub_compressed: false` on the camera node, which is taken into account when
  checking the topic.  Asking to record the compressed topic of the back camera
  is therefore a configuration error;
- `video_width`/`video_height` are explicit because the 1280x1024 camera
  parameter file has a different image size while recording stays 640x480 (the
  old `VIDEO_WIDTH_BACK`/`VIDEO_HEIGHT_BACK` default);
- the old recording environment overrides (`TOPIC_CAMERA_BACK`,
  `TOPIC_CAMERA_BACK_IS_COMPRESSED`, `VIDEO_WIDTH_BACK`, `VIDEO_HEIGHT_BACK`)
  are no longer read: edit `image_record.yaml` instead;
- `stream_name`, `stream_enable_topic` and `video_dir` are still `camera3`,
  `camera3/stream_enable` and `/video_data/camera3/videos_cpp`;
- `TZ` and `VIDEO_SAVE_DAYS` are read from the container environment; when
  absent the launch provides `TZ=Asia/Shanghai` and `VIDEO_SAVE_DAYS=5.0`
  (external values win).  `PRODUCT_ID`, `RTMP_SERVER_ADDRESS` and
  `RTMP_VIDEO_SECRET` are read by `cpp_video_stream` from the same environment
  and passed through unchanged;
- `disk_usage_threshold` precedence: `image_record.yaml` entry value, else the
  `DISK_USAGE_THRESHOLD` environment variable, else 85.0.

Node names: container `fused_usbcam_back`, camera `fused_rgb_cam_back`, recorder
`fused_img_stream_back` (short suffix form `back` derived from the camera name
`rgb_camera_back`; topics still use the `/rgb_camera_back/...` namespace and
`image_record.yaml` still keys on `rgb_camera_back`).

`record_topic` also follows the multi-camera fusion rules: a topic the back
camera publishes is fused into the container; a topic under
`rgb_camera_back/...` that the camera does not publish is a configuration
error; a topic under another prefix starts the recorder as an independent
`image_stream_node` process next to the container.

Existing robots that already have a seeded `/map/config/usb_cam/image_record.yaml`
without the `rgb_camera_back` entry must add it (or remove the file so it is
seeded again from the new package default); the launch fails fast otherwise.

## Effect of disabling nodes

- without `stream`: no recording under `/video_data/<stream_name>/videos_cpp`,
  and `/camera3/stream_enable` is not consumed;
- without `apriltag`: no `/start_detect_apriltag` service and no
  `/pose_with_id` output (docking must not rely on it on that robot).

Both back-camera launches share `launch/container_components.py`, so the
selection behaves identically at 640x480 and 1280x1024.

Driver frame validation and the consecutive-failure escalation are described in
[frame_sanity.md](frame_sanity.md).

## Topic remapping

The back camera must publish under `/rgb_camera_back/...`, while the other RGB
cameras use their own namespaces:

| node topic | remapped to |
|---|---|
| `image_raw` | `/rgb_camera_back/image_raw` |
| `image_raw/compressed` | `/rgb_camera_back/compressed` |
| `camera_info` | `/rgb_camera_back/camera_info` |

`rgb_camera_back_640x480.launch.py` now applies these mappings **explicitly** in
the `ComposableNode` and prints them at startup:

```text
[usb_cam] rgb_camera_back remappings: [('image_raw', 'rgb_camera_back/image_raw'), ...]
```

This deliberately does not depend on `CameraConfig`'s auto-remapping, which can
be missing in older installed copies or different pydantic versions.

If the actual topic is still `/image_raw`:

1. check that the launch log above is present; if not, manager launched an old
   `/capella` copy of the launch;
2. compare `ros2 pkg prefix usb_cam` in the manager environment with the shell;
3. check the node's topics with
   `ros2 node info /fused_rgb_cam_back` (it should list
   `/rgb_camera_back/image_raw`, not `/image_raw`).

`back_640x480.yaml` contains driver/format parameters only; topic names are
controlled by the launch remappings, not by that YAML.

## Why remappings disappeared after a restart

`launch_ros.descriptions.ComposableNode` stores `remappings` as a **generator**
(`normalize_remap_rules()` uses `yield from`).  The first
`LoadComposableNodes` consumes that generator.

The respawn handler used to reuse the same `ComposableNode` objects:

```python
container = ComposableNodeContainer(...)
load_nodes = LoadComposableNodes(composable_node_descriptions=nodes, ...)
OnProcessStart(target_action=container, on_start=[load_nodes])
```

The first process got the remaps; every respawned container got none, so the
node published `/image_raw` again.

Both back launches now rebuild the descriptions on every start:

```python
def make_nodes():
    return [ComposableNode(..., remappings=BACK_REMAPPINGS)]

def load_nodes(context):
    return [LoadComposableNodes(
        composable_node_descriptions=make_nodes(),
        target_container=container,
    )]

OnProcessStart(target_action=container,
               on_start=[OpaqueFunction(function=load_nodes)])
```

`OpaqueFunction` creates a new `LoadComposableNodes` action with fresh
`ComposableNode` objects each time the container starts, so remappings are
applied after every respawn.

Front/left/right use the same container layout; see
[multi_camera_container.md](multi_camera_container.md).
