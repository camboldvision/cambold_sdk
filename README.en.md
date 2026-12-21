# CamBold SDK

[简体中文](README.md) | **English**

CamBold SDK provides the same C API for desktop applications and applications
running on the camera. Include `cb_sdk.h` and link `CamBold::SDK` to control the
camera and receive JPEG images, rectified stereo pairs, IMU samples, synchronized disparity and color,
SLAM poses, and maps. Public functions use the `cb_*` prefix; constants use `CB_*`.

## Source layout

```text
cambold_sdk/
  include/             Public C headers
  src/                 Runtime, decoding, USB transport, and video capture
  src/local/           On-board sockets, shared memory, and terminal support
  src/slam/            SLAM protocol, client, and incremental map cache
  third_party/         Bundled dependencies and their licenses
  cmake/               USB dependency build configuration
  examples/camera.c    The same C example for both backends
```

The SDK directory can be distributed independently of Viewer and the on-board
algorithm source. Dependencies are bundled; the build does not download them.
The implementation uses C11/C++17. Public headers support C and C++, and CMake
handles static library dependencies. See [THIRD_PARTY.md](THIRD_PARTY.md) for licenses.

## Add the SDK to an application

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_camera_app LANGUAGES C CXX)
set(CB_SDK_BACKEND USB CACHE STRING "") # Use LOCAL for on-board applications.
add_subdirectory(path/to/cambold_sdk sdk)
add_executable(my_camera_app main.c)
target_link_libraries(my_camera_app PRIVATE CamBold::SDK)
```

`CB_SDK_BACKEND` selects the transport:

| Backend | Application runs on | Control, IMU, rectified stereo, disparity, SLAM | Raw images |
| --- | --- | --- | --- |
| `USB` | Windows, Linux, or macOS computer | USB bulk | Raw UVC MJPEG: Windows Media Foundation; libuvc + libusb on Linux/macOS |
| `LOCAL` | The camera's Linux system | `/run/soc-camera/sdk.sock` | JPEG from the capture service's shared memory |

Windows/macOS default to USB; Linux AArch64 defaults to LOCAL. Explicitly select
USB when using an AArch64 Linux computer as an external host. LOCAL requires
matching `stereo_imu_capture` and `soc-uvc-broker` services. Updating an application
alone does not add local control support to older capture firmware.

The calling project selects its build directory. A `cross_compile` build still
places executables in `cross_compile/bin`. The SDK does not set global compiler,
cross-library, or executable output paths.

## Build the example

On a desktop computer, install a native C/C++ compiler, CMake, and Ninja, then run:

```sh
cmake -S cambold_sdk -B build/usb -G Ninja -DCB_SDK_BACKEND=USB -DCB_SDK_BUILD_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/usb
```

For the camera, use an AArch64 Linux cross-toolchain. You can also copy the SDK
to the camera and build with a compiler installed there; omit the toolchain option
for a native build.

```sh
cmake -S cambold_sdk -B build/local -G Ninja -DCMAKE_TOOLCHAIN_FILE=/path/to/aarch64-toolchain.cmake -DCB_SDK_BACKEND=LOCAL -DCB_SDK_BUILD_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/local
```

Arguments select duration in seconds, IMU, raw video, depth and the optional rectified format (0 off, 1 grayscale, 3 RGB). The last example streams rectified grayscale pairs with IMU.

```sh
cb_camera_example 10 1 1 0
cb_camera_example 10 0 1 1
cb_camera_example 10 1 0 0 1
```

Without a duration, press Ctrl+C to stop. The example prints the device name,
supported frame rates, dimensions, source timestamps, and exposure times. Depth
requires valid device calibration and a model. The example does not change
projection or focal length. Enabling depth may lower and save the camera frame
rate to meet the current mode's limit.

### macOS USB permissions

Raw UVC capture on macOS currently requires administrator privileges:

```sh
sudo ./build/usb/examples/cb_camera_example 10 1 1 0
```

The SDK receives raw MJPEG through libuvc/libusb and extracts camera timestamps,
sequence numbers, and exposure metadata from SCAM APP1. `cb_video_start` succeeds
after the first frame with a valid timestamp arrives; missing frames or invalid
metadata produce an error.

macOS device capture applies to the entire composite USB device. MTP, system
camera applications, and the user ACM interface may be unavailable while capture
is active. Releasing the device can trigger USB re-enumeration. Close other
applications using the camera first. See the
[libusb discussion](https://github.com/libusb/libusb/issues/1014) and
[Apple device-capture documentation](https://developer.apple.com/documentation/iousbhost/iousbhostobjectinitoptions/devicecapture).

## API and data conventions

1. Zero-initialize `cb_config`, set callbacks and `user`, then call `cb_open()`.
2. Wait for a connection event or `cb_connected()`. A successful open starts the asynchronous worker.
3. Allocate request IDs with `cb_next_request_id()` before submitting settings.
4. Match `CB_EVENT_RESULT` by request ID. A return value of 0 only means the request was queued.
5. Call `cb_video_close()` and `cb_close()` before exiting.

| Feature | Main APIs |
| --- | --- |
| Version and enumeration | `cb_sdk_version`, `cb_sdk_version_numbers`, `cb_enumerate_devices`, `cb_open_ex` |
| Device name and connection | `cb_get_device_name`, `cb_get_device_id`, `cb_get_device_serial`, `cb_get_device_info`, `cb_connected`, `cb_refresh_connection` |
| Settings and capabilities | `cb_request_device_config`, `cb_decode_device_config`, `cb_set_frame_rate` |
| JPEG | `cb_video_open`, `cb_video_open_ex`, `cb_video_start/stop/close`, `cb_video_frame` callback |
| IMU | `cb_set_imu_output`, `CB_EVENT_IMU_BATCH`, `cb_decode_imu_batch` |
| Rectified stereo | `cb_set_rectified_stereo`, `cb_get_rectified_stereo`, `cb_decode_rectified_stereo` |
| Depth and color | `cb_set_disparity_enabled`, `cb_get_disparity` |
| Disparity filtering | `cb_set_disparity_filter_enabled`; query `CB_STEREO_FILTER_SUPPORTED/ENABLED` in stereo status |
| Projection and 3D coordinates | `cb_set_disparity_config_v2`, `cb_set_disparity_config_ex`, `cb_disparity_to_point` |
| SLAM | `cb_slam_start/stop`, `cb_slam_start_with_hfnet`, `cb_slam_set_processing`, `cb_slam_set_elevator`, `cb_slam_get_pose`, `cb_slam_poll_json` |
| Calibration | `cb_calibration_command`, `cb_get_calibration_status`, `cb_get_calibration_preview`, `cb_request_calibration_report` |
| Byte stream | `cb_passthrough_open`, `cb_passthrough_read`, `cb_passthrough_write`, `cb_passthrough_close` |
| System and terminal | `cb_request_metrics`, `cb_debug_open/read/write/close` |

Once the SLAM connection is ready, start CPU feature processing with

```c
cb_slam_options options = {"office_orb", CB_SLAM_NEW, 0};
int rc = cb_slam_start_with_hfnet(host, &options, 0);
```

The last argument selects CPU FAST, LK optical flow and ORB bag-of-words retrieval (0) or HFNet (1, the default for `cb_slam_start`). Dense reconstruction and separate depth previews can still use the NPU. The choice is fixed until STOP. Reopen a map with the same feature mode. CPU mode returns `-ENOTSUP` when the service lacks `start_fast_orb`.

A zero return means the request was submitted. Use `cb_slam_poll_json` to inspect `state.feature_mode` (`hfnet` or `fast_orb`), `state.feature_profile` and the final state. Check `state.error_code`, `state.last_error` and `state.last_result.message` for failures. Update both SLAM and the capture service to receive detailed diagnostics.

Image, IMU, depth, and pose timestamps use the camera's `CLOCK_MONOTONIC` in
nanoseconds. Image timestamps are exposure midpoints. Depth and synchronized RGB
retain the source image timestamp, rather than inference-completion or host-arrival
time. Disparity contains FP16 bit patterns; color is RGB565. `cb_get_disparity`
atomically copies both planes from one frame. Use `cb_disparity_to_point` for both
perspective and cylindrical projections.

Disparity visibility filtering can be switched during inference. It removes
pixels outside the right view and occluded regions. The switch is stored only
in camera RAM, defaults to enabled after restart, and never writes EEPROM.
Disabling and re-enabling the depth preview preserves its current value.

After initialization, poses update at the 200 Hz IMU rate. Both backends subscribe
at 200 Hz by default. `cb_slam_get_pose()` returns the latest valid pose. Applications
that require this rate should read on a separate thread and distinguish samples by
`timestamp_monotonic_ns`. Rendering runs independently of data reception.

Callback data remains valid only until the callback returns. Video, control, and
depth callbacks can run concurrently. Copy or queue data for expensive processing
on application threads and protect shared state. Do not close the SDK or wait
synchronously for another callback inside a callback. Release SDK-allocated SLAM
JSON with `cb_slam_free_json`; other output buffers belong to the caller.

Negative results follow `-errno`. `-EAGAIN` means no new data; `-ENOSPC` means
insufficient buffer capacity. Calibration and model errors are
`CB_STEREO_CALIBRATION_ERROR` and `CB_STEREO_MODEL_ERROR`.

The SDK reconnects automatically, but does not replay settings. Resubscribe as
needed after a new connection event. USB sends a heartbeat every two seconds.
After an application exits unexpectedly or disconnects, the service releases that
USB connection's subscriptions and SLAM communication session after ten seconds
without requests. LOCAL sessions are released when their socket closes. Releasing
a communication session neither deletes maps nor sends a stop command to SLAM.

To install the SDK, run `cmake --install build/usb --prefix /path/to/sdk`. Set
`CMAKE_PREFIX_PATH`, call `find_package(CamBoldSDK CONFIG REQUIRED)`, and link
`CamBold::SDK`. Installed libraries are specific to the selected platform and
backend; distribute the source directory for cross-platform builds.

### Getting rectified left and right images

SDK 1.2 supports calibrated cameras advertising `CB_CAP_RECTIFIED_STEREO` over USB and LOCAL. The stream uses the current camera geometry and does not start depth inference, SLAM or UVC. Stop streaming before changing stereo geometry.

1. After connecting, call `cb_set_rectified_stereo(camera, CB_RECTIFIED_GRAY8, id)` or select `CB_RECTIFIED_RGB24`. Older firmware returns `-ENOTSUP`. Check the matching `CB_EVENT_RESULT` after queuing the request.
2. Poll with `cb_get_rectified_stereo(camera, after_id, &info, left, left_capacity, right, right_capacity)`. Start with a zero ID, null buffers and zero capacities. A return of `-EAGAIN` means no newer frame is available. On `-ENOSPC` the SDK fills `info` and leaves both buffers untouched. Allocate `info.eye_bytes` bytes per eye and retry. On success, pass `info.frame_id` as the next ID. Reset it after reconnecting or restarting the stream.
3. For direct access within `CB_EVENT_RECTIFIED_STEREO`, use `cb_decode_rectified_stereo(event->payload, event->payload_size, &info, &left, &right)`. The two read-only views expire when the event handler returns. Copy pixels before handing them to another thread.
4. Call `cb_set_rectified_stereo(camera, CB_RECTIFIED_OFF, id)` to unsubscribe this connection.

Each `cb_rectified_stereo` describes one synchronized pair with per-eye dimensions and byte stride. RGB24 is interleaved R, G, B. The left exposure midpoint uses the IMU clock in nanoseconds. Each pair includes projection, intrinsics, baseline in metres and row-major 4×4 transforms from each rectified camera to the IMU. See [camera.c](examples/camera.c).

## On-board calibration tasks

USB and LOCAL use the same `cb_calibration_*` APIs. Firmware must advertise
`CB_CAP_CALIBRATION`; older firmware returns `-ENOTSUP`.

Use `cb_calibration_start_camera()` in calibration mode to select the model and target independently. Zero-initialize `cb_camera_calibration_options` and set `struct_size`. Set `camera_model` to `CB_CALIBRATION_KB4` or `CB_CALIBRATION_TRIPLE_SPHERE`. For `CB_TARGET_CHARUCO` use DICT_7X7_1000, count all squares in `rows` and `cols` and set `size_metres` to the measured square edge. With odd column counts, set `charuco_layout` to `CB_CHARUCO_TOP_LEFT_BLACK` or `CB_CHARUCO_TOP_LEFT_MARKER` for both calibration and epipolar validation. Even column counts also support `CB_CHARUCO_AUTO`. For `CB_TARGET_APRILGRID` count tags and supply the black edge length and `tag_spacing`. KB4 or ChArUco requires `CB_CAP_KB4_CHARUCO`. The original START_CAMERA command keeps the Triple Sphere and AprilGrid defaults.

`cb_calibration_command()` is asynchronous. A return value of 0 means queued.
Wait for `CB_EVENT_CALIBRATION_STATUS` with the same `request_id` and inspect
`ok/error`. Events without a request ID are periodic status updates, with fields
including `version=1`, `task`, `phase`, `step`, `hardware_ready`, `quiet_elapsed_s`,
`remaining_s`, `coverage_percent`, `iteration/max_iterations`, `cost`, and
`heartbeat_ns`. `cb_get_calibration_status()` copies the latest status, or `{}`
before the first update.

The normal sequence is `ENTER` → wait for `hardware_ready` → `START_IMU` or
`START_CAMERA` → `SOLVE` → wait for `task=completed` → `LEAVE`. Use `CANCEL` to
cancel capture or solving, then wait for completion/cancellation before `LEAVE`.
Writing and read-back verification cannot be cancelled. `START_CAMERA` requires
the actual target dimensions in `cb_calibration_options` and valid IMU noise
parameters in the shared YAML. `START_IMU` requires at least 7,200 seconds of
continuous stationary capture before `SOLVE`.

Calibration pauses regular IMU, depth, and SLAM bulk transfers. Raw UVC preview
remains available. Temporary 30 fps settings are restored on `LEAVE`. Stop
recording and SLAM before entering. Switching pages or disconnecting the SDK does
not cancel an on-board task; query its status after reconnecting.

Preview is available through `CB_EVENT_CALIBRATION_PREVIEW` or
`cb_get_calibration_preview()`. Event payloads start with 32 bytes of little-endian
metadata: `version/width/height/camera_count` (4 bytes each), then
`sequence/timestamp_ns` (8 bytes each), followed by JPEG. The getter fills
`cb_calibration_preview` and copies JPEG separately. Preview combines both raw
images with historical corner coverage; calibration uses original-resolution
coordinates. Process images outside callbacks.

`cb_request_calibration_report()` reads reports asynchronously without `ENTER`,
with identical backend behavior. Kinds are `CB_CALIBRATION_REPORT_CURRENT`
(current YAML), `CB_CALIBRATION_REPORT_JOINT` (stereo and camera–IMU), and
`CB_CALIBRATION_REPORT_IMU` (static noise). A matching status reply contains
`ok/error`; successful replies include:

```json
{"ok":true,"report_chunk":{"kind":"joint","revision":123,"offset":0,"total":20000,"data":"..."}}
```

Start with `revision=0, offset=0`. Subsequent requests use the returned revision
and accumulated data length. Chunks are at most 8,192 bytes; reports are at most
2 MiB. `data` contains ASCII JSON text with non-ASCII characters escaped. Append
in offset order until `total` is reached. Verify the complete ASCII text's
FNV-1a-32 against `revision`, then parse JSON. Restart from zero if the report
changes or the connection fails. Report chunks do not replace periodic status.

Current parameters are read from YAML on request. Detailed reports persist when
their calibration stage completes and include the YAML snapshot used at that
time. Reports have `version=1` and `kind=current/joint/imu`. Joint reports
use retained corners for all error statistics and plots. Historical YAML alone
cannot reconstruct error curves. Missing detailed reports return an error; check
`reports.current/joint/imu` in status for availability.

## Bidirectional passthrough

SDK 1.3 multiplexes an ordered byte stream over an existing USB or LOCAL connection. Image and IMU streams can share the same `cb_t`. The camera must advertise `CB_CAP_PASSTHROUGH`. Use these calls outside SDK event handlers after connecting.

| Call | Behavior |
| --- | --- |
| `cb_passthrough_open(camera, timeout_ms)` | Returns 0 on success, `-EBUSY` for an existing stream, `-ENOTSUP` on older firmware and `-ECONNREFUSED` when the service is unavailable |
| `cb_passthrough_write(camera, data, size, timeout_ms)` | Returns the number of bytes accepted by the on-camera socket, up to 4096. A write timeout returns `-ETIMEDOUT` and invalidates the stream because delivery is uncertain |
| `cb_passthrough_read(camera, data, capacity, timeout_ms)` | Returns the number of bytes received, or 0 on timeout. Unread data remains available. Use a zero timeout to poll |
| `cb_passthrough_close(camera)` | Wakes waiters and closes this stream. Returns 0 on success. Other streams remain active |

Use positive timeouts in milliseconds for open and write. Errors are negative. One reader and one writer may run concurrently. Handle short transfers and message framing in the application. Reopen after a disconnect. Close and join all users of the stream before releasing the camera.

Each open connects to a fixed Unix stream socket at `/run/cambold-passthrough/stream.sock`. SDK clients cannot select other local paths. The service defines its own protocol and authentication. This project uses the endpoint for SE02 authorization and leaves the user ACM port free.

## Multiple applications

Each LOCAL connection has independent IMU/depth subscriptions and frame caches.
Closing one connection releases only its demand. Capture continues for USB and
other LOCAL clients. The broker manages video subscriptions separately. Frame
rate, projection, and focal length are device-wide settings.

One SDK connection controls the SLAM communication session and incremental map
sync at a time. Other clients can continue using camera, IMU, and depth and retry
SLAM after the controlling connection releases it. USB automatically disables
its IMU upload during dense SLAM; enable requests return `-EBUSY`. The restriction
ends after stop/failure, but upload is not automatically restored. LOCAL has no
such restriction, and the algorithm's internal IMU continues running. Sparse
SLAM can run alongside independent depth preview.

When `state.capabilities` includes `runtime_map_mode`, call
`cb_slam_set_map_mode(camera, CB_SLAM_LOCALIZATION)` to freeze the current
map or pass `CB_SLAM_RESUME` to extend it in place. VIO, the map name,
`run_id` and `epoch` stay unchanged. Wait for the first keyframe on a new
map. An existing map must be localized before mapping can write to it.
Zero means queued. Check `state.last_result`, wait for `map_mode_pending`
to clear and verify `map_mode`. Localization retains earlier mapping work.
Stop before switching maps or starting a new one.

When `state.capabilities` includes `runtime_map_save` and `state.map_pending_save`
is true, call `cb_slam_save_map(camera)` to save without stopping SLAM or changing
mode. Zero means queued. `state.map_saving` indicates a save in progress.
Check `state.last_result` for the `SAVE_MAP` result. Each successful request
increments `state.map_save_count` and refreshes the map list. New observations
can set `map_pending_save` again immediately. Later saves use the same file.
A normal `cb_slam_stop(camera)` still saves any remaining updates.

`cb_slam_set_processing(camera, backend_enabled, dense_reconstruction)` selects
the next run's settings while idle and switches modes while running. Disabling
the backend also disables dense reconstruction; frontend poses continue and the
existing map is retained. Re-enabling resumes processing. Check
`backend_enabled`, `dense_reconstruction`, and `processing_options_pending` in
SLAM JSON. Dense reconstruction processes new frames only; depth not recorded
during sparse mapping is not reconstructed later.

Elevator motion estimation defaults to disabled and has no configuration-file
switch. Call `cb_slam_set_elevator(camera, 1)` to enable it or pass `0` to disable
it. While idle, this selects the next run's setting. During a run, it takes effect
at a frame boundary without restarting SLAM. Disabling preserves estimated world
position and velocity and restores normal tracking/mapping. Re-enabling collects
new start/stop evidence. A return value of 0 means queued; confirm using
`elevator_enabled`, `elevator_options_pending`, and the operation result.

## Migration from older interfaces

`host_sdk_app` is now `cambold_viewer`, and SDK source is in this directory.
Include `cb_sdk.h` and link `CamBold::SDK`. `sc_host_*` became `cb_*`,
`sc_host_uvc_*` became transport-independent `cb_video_*`, and `SC_HOST_*`
constants became `CB_*`. Old symbol aliases are not provided. Update headers
and libraries together and rebuild applications. USB protocol numbers, JPEG
metadata identifiers, and units remain compatible.

`camera_client`, `camera_ipc`, and `stereo_local` are internal capture/algorithm
IPC components, outside the public SDK's stable API.

## License

First-party CamBold SDK code is licensed under the [Apache License 2.0](LICENSE),
copyright CamBold contributors. Third-party components retain their own licenses
and copyright notices; see [THIRD_PARTY.md](THIRD_PARTY.md).

### Device capabilities and dynamic buffers

The board advertises and validates resolutions, frame rates and modes. The SDK has no device resolution caps or frame-rate whitelist. Read `mode_count` with `cb_decode_stereo_status()`, then decode caller-owned mode storage with `cb_decode_stereo_modes()`. Use `cb_decode_frame_rates()` for the rate list. A null output pointer queries the required count and returns `-ENOSPC`. Allocate disparity planes using the dimensions returned by `cb_get_disparity()`.

This update removes the fixed `cb_stereo_status.modes` and `cb_device_config.frame_rates` arrays. Rebuild client applications against the updated API; see `examples/camera.c` and Wiki chapter 2.

### On-device epipolar validation

When `CB_CAP_EPIPOLAR_VALIDATION` is advertised, `cb_epipolar_command()` starts, pauses, resumes, clears, or stops validation. Stop depth inference, SLAM, and calibration first. Fill `cb_epipolar_options.struct_size`, tag rows/columns, and spacing for the same AprilGrid used by joint calibration. For ChArUco set `target_type = CB_TARGET_CHARUCO` and use square counts in `tag_rows` and `tag_cols`. Spacing is ignored. No calibration ENTER or physical target size is required.

For plain chessboard validation check `CB_CAP_EPIPOLAR_CHESSBOARD`, zero-initialize `cb_epipolar_options`, set `struct_size` and select `CB_TARGET_CHESSBOARD`. Set `tag_rows` and `tag_cols` to the inner corner counts. A 7 by 10 square board requires 6 by 9 inner corners in each eye. Only complete frames are accumulated. AprilGrid and ChArUco support partial views with shared corner IDs.

Send `CB_EPIPOLAR_STATUS` about every two seconds to renew the task. A transient 30Hz capture lease restores the original rate on stop and never writes EEPROM. It expires after 15 seconds without renewal. Command replies arrive as `CB_EVENT_CALIBRATION_STATUS` with `channel: "epipolar"` and the original request ID. The `epipolar` object in `cb_get_calibration_status()` provides state and errors.

`cb_get_epipolar_preview()` atomically copies a same-frame stereo JPEG and JSON. Null buffers query both required sizes; JSON size includes its terminating NUL. Insufficient buffers return `-ENOSPC`; no newer result returns `-EAGAIN`. Each `points` entry is `[id,xL,yL,xR,yR,yL-yR]`. The two `grids` hold per-eye cells as `[count,signed_mean,mean_absolute_error,RMS,maximum_absolute_error]`. Coordinates and errors use native, unrotated rectified pixels; zero-count cells are unobserved. Event consumers can use `CB_EVENT_EPIPOLAR_PREVIEW`, whose payload is the complete version-2 frame packet.

### Multi-device enumeration and v1.1 extensible APIs

SDK 1.1.0 remains 100% backward-compatible with the 1.0.0 C API and adds extensible APIs whose option/info structs carry `struct_size` for ABI evolution:

- **Version queries**: `cb_sdk_version()` and `cb_sdk_version_numbers()` report the runtime SDK version.
- **Device enumeration and targeted open**: Call `cb_enumerate_devices()` to list available USB or LOCAL cameras (`device_id`, serial, product name, VID/PID, USB location, flags). Use `cb_open_ex()` with `device_id` (and optional VID/PID) to bind to a specific camera; omitting `device_id` when multiple cameras are attached returns an error asking the caller to select one explicitly.
- **Bound video streams**: Call `cb_video_open_ex()` with `options.host` (or an explicit `device_id` and preferred resolution) to bind the matching UVC/LOCAL video stream to the selected control connection.
- **Device info**: After connecting, call `cb_get_device_id()`, `cb_get_device_serial()`, and `cb_get_device_info()` to retrieve identifiers, protocol version, capabilities, IMU ODR, and default video parameters.
- **Extensible stereo config**: `cb_set_disparity_config_v2()` supports partial updates via `field_mask` (projection, model, focal scale, disparity filter, etc.). It sends the v2 wire format when the camera advertises `CB_CAP_EXTENSIBLE_STEREO_CONFIG` and automatically falls back to legacy v1.0 requests on older firmware.
