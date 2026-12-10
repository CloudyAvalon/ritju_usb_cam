# Back-camera composable container: component selection

`rgb_camera_back_640x480.launch.py` and `rgb_camera_back_1280x1024.launch.py`
start one `component_container_mt` named `usb_cam_with_image_stream_container`.
Besides `usb_cam::UsbCamNode` it can host two optional nodes:

| component | node | provided by |
|---|---|---|
| `camera` (mandatory) | `rgb_camera_back` | `usb_cam` |
| `stream` (optional) | `cpp_image_stream_node_back` | `cpp_video_stream` |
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
[usb_cam] back-camera container components: camera+stream
```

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
   `ros2 node info /rgb_camera_back` (it should list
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
