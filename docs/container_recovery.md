# Mixed container recovery on camera failure

The back-camera launch puts `usb_cam`, `cpp_video_stream` and `apriltag` in one
`component_container_mt`.  When the camera component fails during startup, the
container process must **exit** for the launch-level
`respawn=True, respawn_delay=10` policy to restart it.

Calling `rclcpp::shutdown()` from inside the component is not enough: the
container keeps running (and the other components stay loaded) even though the
camera node has no timer / no device.  The result is a camera stack that is
alive but never recovers without a manual restart.

## Fix

`UsbCamNode::fatalExit()` now:

1. logs `FATAL` with the reason;
2. flushes stdout/stderr;
3. calls `rclcpp::shutdown()`;
4. calls `_Exit(EXIT_FAILURE)`.

It deliberately does **not** run component destructors first: a wedged V4L2 fd
can block teardown, and the kernel releases the fd when the process dies
anyway.

Fatal paths that use it:

- `Failed to configure camera` (device open / S_FMT / G_FMT / REQBUFS errors);
- `Failed to start camera stream`;
- unknown `io_method`;
- invalid `publish_rate`;
- consecutive-bad-frame escalation (`frame_sanity_max_consecutive`).

## Expected logs

```text
[FATAL] ... Failed to configure camera: Cannot access /dev/rgb_camera_back: No such file or directory
[ERROR] [component_container_mt-1]: process has died [pid ..., exit code 1, ...]
[INFO] [component_container_mt-1]: process started with pid ...
```

The last line is the launch respawn about 10 s later.  Each respawn is
followed by

```text
[usb_cam_with_image_stream_container_rgb_camera_back]: Load Library: .../libusb_cam_node.so
[usb_cam_with_image_stream_container_rgb_camera_back]: Instantiate class: ...UsbCamNode
```

because the launches no longer rely on `ComposableNodeContainer`'s one-shot
component load.  They start the container with an empty description list and
register:

```python
RegisterEventHandler(OnProcessStart(
    target_action=container,
    on_start=[LoadComposableNodes(
        composable_node_descriptions=nodes,
        target_container=container,
    )],
))
```

`OnProcessStart` fires for the initial process and for every respawn, so the
camera, recorder and AprilTag components are loaded again each time.

## Trade-off

The whole mixed container restarts, including the recorder and AprilTag
detector.  That is intentional for a camera failure: the downstream consumers
need a working image source.  If a deployment needs camera-only recovery, run
`usb_cam` in a separate container/launch instead of the mixed container.
