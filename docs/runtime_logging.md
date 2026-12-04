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

Every 5 s (`usb_cam::kLogThrottleMs`) `update()` logs:

```text
usb_cam heartbeat: captured=1234 bad=0 capturing=true no_frame=0.1s last_error=
```

Fields:

- `captured`: successful frames processed since startup;
- `bad`: frames rejected by the sanity/decoder checks;
- `capturing`: `UsbCam::is_capturing()`;
- `no_frame`: seconds since the last successful frame;
- `last_error`: last `last_frame_error()` (empty when healthy).

This runs even when no frame is published, so a healthy stream now produces a
line every few seconds.

### No-frame warning

If `no_frame > 5 s`, `update()` additionally logs `WARN_THROTTLE`:

```text
no frame for 6.2s: select timeout after 5s
```

`select` itself has a 5 s timeout, so the first warning appears after roughly
5–10 s of no data.

## Interpretation

| Log | Meaning |
|---|---|
| heartbeat with `captured` increasing | camera is producing frames |
| heartbeat with `captured` frozen, `no_frame` growing | timer alive, device/pipeline not producing |
| `no frame for ...: select timeout after 5s` | no V4L2 buffer completed |
| `capture loop exception: ...` | unexpected error caught; timer keeps running |
| no heartbeat at all | timer is not running / node not loaded |

The heartbeat does not fix a stalled device; it makes the failure visible and
keeps the timer alive.  If the camera is wedged, `frame_sanity`/manager restart
policy can still act on the error.
