# Runtime logging and no-frame watchdog

Two problems made a stalled camera look "alive but silent":

1. `UsbCam::grab_image()` threw `"select timeout"` from the timer callback when
   the device produced no frame for 5 s.  An exception out of the timer can
   stop that callback while the process/node stays alive.
2. Normal operation intentionally logged almost nothing, so there was no way
   to tell "timer alive, no frames" from "node doing nothing".

## Changes

### `select` timeout is not an exception

`grab_image()` now:

- sets `m_last_frame_error` to `"select timeout after 5s"` (or
  `"select failed: errno=..."`);
- logs `WARN_THROTTLE`;
- returns `false`.

`read_frame()` exceptions are caught in `grab_image()` and converted to
`m_last_frame_error` as well.  `UsbCamNode::update()` also wraps the capture
call in `try/catch` as a final guard.

### INFO_THROTTLE heartbeat

The heartbeat runs in a **separate watchdog thread**, not in the capture
callback, so it keeps printing even if the capture callback blocks inside
`grab_image()` / GPU undistort. Every 5 s
(`usb_cam::kLogThrottleMs`) it logs:

```text
usb_cam heartbeat: captured=1234 bad=0 no_frame=0.1s capture_blocked=0.0s
```

Fields:

- `captured`: successful frames processed since startup;
- `bad`: frames rejected by the sanity/decoder checks;
- `no_frame`: seconds since the last successful frame;
- `capture_blocked`: how long the current `update()` has been inside
  `take_and_send_image()` (0 when not in a capture).

If `capture_blocked > 10 s`, the watchdog logs a fatal message and exits the
container so launch / manager can restart it.  This is the GPU-undistort /
V4L2-hang guard.

### GPU stage logs

`gpuUndistort()` now logs one-time markers:

```text
gpuUndistort: querying CUDA device count
gpuUndistort: uploading maps
gpuUndistort: uploading image
gpuUndistort: remap
gpuUndistort: download
```

If the last line before the heartbeat stops is `remap`/`download`, the hang is
inside OpenCV CUDA, not in V4L2.  In that case disable GPU undistort for that
camera:

```yaml
undistort_image_gpu: false
```

## Interpretation

| Log | Meaning |
|---|---|
| heartbeat with `captured` increasing | camera is producing frames |
| heartbeat with `captured` frozen, `no_frame` growing | timer alive, device/pipeline not producing |
| heartbeat with `capture_blocked` growing to >10 s | capture callback is stuck (often GPU undistort) |
| `gpuUndistort: remap/download` is the last log | GPU undistort is the hang point |
| `capture loop exception: ...` | unexpected error caught; timer keeps running |
| no heartbeat at all | timer not running / node not loaded / heartbeat thread not started |

The heartbeat does not fix a stalled device; it makes the failure visible and
keeps the timer alive.  If the camera is wedged, `frame_sanity`/manager restart
policy can still act on the error.
