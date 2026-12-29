/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CB_SDK_H
#define CB_SDK_H

#include <stddef.h>
#include <stdint.h>

#define CB_SDK_VERSION_MAJOR 1
#define CB_SDK_VERSION_MINOR 0
#define CB_SDK_VERSION_PATCH 0
#define CB_SDK_STRINGIFY_IMPL(x) #x
#define CB_SDK_STRINGIFY(x) CB_SDK_STRINGIFY_IMPL(x)
#define CB_SDK_VERSION \
    CB_SDK_STRINGIFY(CB_SDK_VERSION_MAJOR) "." CB_SDK_STRINGIFY(CB_SDK_VERSION_MINOR) "." \
    CB_SDK_STRINGIFY(CB_SDK_VERSION_PATCH)

/* One public C ABI for applications on a PC and on a CamBold camera.
   Select CB_SDK_BACKEND=USB or LOCAL at CMake configure time. No application
   source changes are required. Initialize all option structs with zero. */

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct cb cb_t;
    typedef struct cb_video cb_video_t;

    enum cb_event_type
    {
        CB_EVENT_CONNECTED = 1,
        CB_EVENT_DISCONNECTED = 2,
        CB_EVENT_RESULT = 3,
        CB_EVENT_METRICS = 4,
        CB_EVENT_IMU_STATUS = 7,
        CB_EVENT_STREAM_STATUS = 8,
        CB_EVENT_ERROR = 9,
        CB_EVENT_FRAME_META = 10,
        CB_EVENT_IMU_BATCH = 11,
        CB_EVENT_SENSOR_STATUS = 12,
        CB_EVENT_DEVICE_CONFIG = 13,
        CB_EVENT_STEREO_STATUS = 14,
        CB_EVENT_DISPARITY = 15,
        CB_EVENT_CALIBRATION_STATUS = 16,
        CB_EVENT_CALIBRATION_PREVIEW = 17,
        CB_EVENT_EPIPOLAR_PREVIEW = 18,
        CB_EVENT_RECTIFIED_STEREO = 19
    };

    typedef struct cb_event
    {
        enum cb_event_type type;
        uint64_t request_id;
        int32_t result;
        int32_t enabled;
        const uint8_t *payload;
        size_t payload_size;
        const char *text;
    } cb_event;

    typedef void (*cb_event_callback)(const cb_event *event, void *user);

    enum cb_calibration_action
    {
        CB_CALIBRATION_STATUS_QUERY = 0,
        CB_CALIBRATION_ENTER = 1,
        CB_CALIBRATION_START_IMU = 2,
        CB_CALIBRATION_START_CAMERA = 3,
        CB_CALIBRATION_SOLVE = 4,
        CB_CALIBRATION_CANCEL = 5,
        CB_CALIBRATION_LEAVE = 6
    };
    typedef struct cb_calibration_options
    {
        uint32_t tag_rows, tag_cols;
        double tag_size_metres; /* Outer black tag edge, metres. */
        double tag_spacing;     /* Gap / tag edge. Tag36h11, black border 2. */
    } cb_calibration_options;
    enum cb_calibration_model {
        CB_CALIBRATION_TRIPLE_SPHERE = 0, CB_CALIBRATION_KB4 = 1
    };
    enum cb_calibration_target {
        CB_TARGET_APRILGRID = 0, CB_TARGET_CHARUCO = 1,
        CB_TARGET_CHESSBOARD = 2 /* Epipolar validation only. */
    };
    enum cb_charuco_layout {
        CB_CHARUCO_AUTO = 0, CB_CHARUCO_TOP_LEFT_BLACK = 1, CB_CHARUCO_TOP_LEFT_MARKER = 2
    };
    typedef struct cb_camera_calibration_options {
        uint32_t struct_size;
        uint32_t camera_model, target_type;
        uint32_t rows, cols; /* AprilGrid tags or ChArUco squares including the outer ring. */
        double size_metres; /* Black tag edge or full square edge. */
        double tag_spacing; /* AprilGrid only. */
        uint32_t charuco_layout; /* cb_charuco_layout. Choose explicitly for odd columns. */
        /* Optional NUL-terminated name from the charuco_dictionaries array
           returned by cb_get_calibration_status. Empty selects the board default. */
        char charuco_dictionary[64];
        /* Optional id from camera_models. Overrides camera_model when nonempty. */
        char camera_model_id[64];
    } cb_camera_calibration_options;
    /* Same asynchronous START_CAMERA action. The legacy command defaults to
       Triple Sphere + AprilGrid. KB4 or ChArUco requires CB_CAP_KB4_CHARUCO. */
    int cb_calibration_start_camera(cb_t *, const cb_camera_calibration_options *, uint64_t request_id);

    typedef struct cb_calibration_preview
    {
        uint32_t width, height, camera_count;
        uint64_t sequence, timestamp_monotonic_ns;
    } cb_calibration_preview;

    /* Asynchronous: results/status arrive as CB_EVENT_CALIBRATION_STATUS JSON
       (version 1); request_id matches this call. Opening calibration pauses
       ordinary bulk samples, not UVC. A task survives PC disconnection.
       START_CAMERA uses existing valid IMU noise in the shared YAML.
       Use minimum_s, minimum_frames and minimum_imu_samples from the status
       to determine when SOLVE is available.
       LEAVE requires a finished/cancelled task and restores the camera rate. */
    int cb_calibration_command(cb_t *, enum cb_calibration_action, const cb_calibration_options *,
                               uint64_t request_id);
    int cb_get_calibration_status(cb_t *, char *json, size_t capacity);
    /* Copies the newest complete JPEG (both raw eyes with coverage overlay).
       Set *jpeg_size to capacity; ENOSPC returns required size. EAGAIN means
       sequence <= after_sequence. No image pointer survives this call. */
    int cb_get_calibration_preview(cb_t *, uint64_t after_sequence, cb_calibration_preview *,
                                   uint8_t *jpeg, size_t *jpeg_size);

    enum cb_epipolar_action {
        CB_EPIPOLAR_STATUS = 0, CB_EPIPOLAR_START = 1, CB_EPIPOLAR_PAUSE = 2,
        CB_EPIPOLAR_RESUME = 3, CB_EPIPOLAR_CLEAR = 4, CB_EPIPOLAR_STOP = 5
    };
    typedef struct cb_epipolar_options {
        uint32_t struct_size;
        uint32_t tag_rows, tag_cols;
        double tag_spacing; /* Gap / black tag edge; Tag36h11, border 2. */
        uint32_t reserved[4];
        uint32_t target_type; /* cb_calibration_target. Counts are AprilGrid tags,
                                  ChArUco squares or Chessboard inner corners. */
        uint32_t charuco_layout;
        char charuco_dictionary[64]; /* Same names as cb_camera_calibration_options. */
    } cb_epipolar_options;
    /* Validates current board rectification using measured board corners.
       Chessboard requires CB_CAP_EPIPOLAR_CHESSBOARD and a full grid in both
       eyes. AprilGrid and ChArUco use the intersection of observed IDs.
       No calibration ENTER is required. Stop depth/SLAM before START. A transient
       30 Hz capture lease restores the original rate on STOP/disconnect timeout;
       no EEPROM settings change. STATUS renews the 15-second client lease.
       Replies use CB_EVENT_CALIBRATION_STATUS and matching request_id. */
    int cb_epipolar_command(cb_t *, enum cb_epipolar_action, const cb_epipolar_options *,
                            uint64_t request_id);
    /* Atomically copies one same-frame JSON result and stereo JPEG. info uses
       the combined image width. JSON includes both per-eye grids and measured
       corner pairs [id,xL,yL,xR,yR,yL-yR] in native rectified pixel coordinates.
       Both sizes are in/out capacities; JSON size includes the final NUL.
       ENOSPC reports both required sizes; EAGAIN means no newer frame.
       CB_EVENT_EPIPOLAR_PREVIEW also exposes the version-2 binary packet.
       cb_get_calibration_status() contains a separate "epipolar" status object. */
    int cb_get_epipolar_preview(cb_t *, uint64_t after_sequence, cb_calibration_preview *,
                                char *json, size_t *json_size, uint8_t *jpeg, size_t *jpeg_size);
    enum cb_calibration_report_kind {
        CB_CALIBRATION_REPORT_CURRENT = 0,
        CB_CALIBRATION_REPORT_JOINT = 1,
        CB_CALIBRATION_REPORT_IMU = 2
    };
    /* Reads at most 8192 ASCII JSON bytes per reply, without entering calibration.
       CB_EVENT_CALIBRATION_STATUS with this request_id contains ok/error and
       report_chunk:{kind,revision,offset,total,data}. Start with revision=offset=0;
       repeat with returned revision and offset+data.size() until total bytes.
       Verify FNV-1a-32 of the concatenated ASCII data equals revision, then parse
       the JSON. Max 2 MiB. Restart from zero if the report changes or reconnects.
       Reports survive restart; old YAML-only calibrations have no detailed data.
       The API and response are identical for USB and LOCAL transports. */
    int cb_request_calibration_report(cb_t *, enum cb_calibration_report_kind,
                                      uint32_t revision, uint32_t offset, uint64_t request_id);

    /* By default one complete H.264 Annex B access unit, including SPS, PPS, CamBold SEI
       and an IDR picture. No other frame is needed to decode it. The SDK owns
       the buffer until the callback returns. Copy it for asynchronous use. */
    typedef struct cb_video_frame
    {
        const uint8_t *h264;
        size_t h264_size;
        uint64_t sequence;
        /* Board monotonic ns at the left image's optical exposure midpoint.
           Same source value as cb_disparity.timestamp_monotonic_ns.
           Valid only when CB_VIDEO_TIMESTAMP_VALID is set. */
        uint64_t timestamp_monotonic_ns;
        uint32_t width;
        uint32_t height;
        uint32_t flags;
        /* Exposure duration in microseconds for left/right images. Zero means
           unavailable; see CB_VIDEO_EXPOSURE_*_VALID. Rebuild SDK clients when
           upgrading this header. */
        uint32_t exposure_us[2];
        /* Only with CB_VIDEO_ALLOW_MJPEG. When jpeg is non-null, h264 is
           null. The JPEG contains both eyes and CamBold APP1 metadata. */
        const uint8_t *jpeg;
        size_t jpeg_size;
    } cb_video_frame;

    enum cb_video_frame_flags
    {
        CB_VIDEO_TIMESTAMP_VALID = 1u,
        CB_VIDEO_EXPOSURE_LEFT_VALID = 2u,
        CB_VIDEO_EXPOSURE_RIGHT_VALID = 4u
    };

    enum cb_device_config_flags
    {
        CB_CONFIG_FRAME_RATE_VALID = 1u,
        CB_CONFIG_IMU_VALID = 2u
    };
    typedef struct cb_device_config
    {
        uint32_t valid_flags;
        uint32_t frame_rate;
        uint32_t imu_output_enabled;
        uint32_t frame_rate_count;
    } cb_device_config;

    typedef void (*cb_video_frame_callback)(const cb_video_frame *frame, void *user);

    typedef struct cb_video_config
    {
        cb_video_frame_callback callback;
        void *user;
    } cb_video_config;

    typedef struct cb_imu_sample
    {
        uint64_t sequence;
        uint64_t timestamp_monotonic_ns;
        float accel[3];
        float gyro[3];
        float temperature;
        uint32_t flags;
    } cb_imu_sample;

    typedef struct cb_frame_meta
    {
        uint64_t sequence;
        uint64_t timestamp_monotonic_ns;
        uint32_t payload_size;
        uint32_t width;
        uint32_t height;
        uint32_t stride;
        uint32_t format;
        uint32_t flags;
    } cb_frame_meta;

    typedef struct cb_config
    {
        /* NULL: discover USB automatically, or use /run/soc-camera/sdk.sock
           with the LOCAL backend. An explicit LOCAL value is a socket path. */
        const char *control_port;
        /* Reserved transport setting; USB bulk and local sockets ignore baud. */
        uint32_t control_baudrate;
        cb_event_callback callback;
        void *user;
    } cb_config;

    enum cb_stereo_flags
    {
        CB_STEREO_AVAILABLE = 1u,
        CB_STEREO_CALIBRATION_VALID = 2u,
        CB_STEREO_MODELS_VALID = 4u,
        CB_STEREO_ENABLED = 8u,
        CB_STEREO_FILTER_SUPPORTED = 16u,
        CB_STEREO_FILTER_ENABLED = 32u
    };
    enum cb_stereo_error
    {
        CB_STEREO_CALIBRATION_ERROR = -2001,
        CB_STEREO_MODEL_ERROR = -2002
    };
    enum cb_stereo_model_type
    {
        CB_STEREO_MODEL_UNSPECIFIED = 0,
        CB_STEREO_MODEL_STANDARD = 1,
        CB_STEREO_MODEL_HIGH_ACCURACY = 2,
        CB_STEREO_MODEL_ULTRA_HIGH_ACCURACY = 3
    };
    typedef struct cb_stereo_mode
    {
        uint32_t id, width, height, network_width, network_height;
        uint32_t projection; /* 0 perspective/horizontal, 1 cylindrical/vertical. */
        uint32_t max_fps;    /* Reported by the device; zero means not reported (status v1). */
        uint32_t model_type; /* Device-reported public class; zero for status v1-v5. */
    } cb_stereo_mode;
    typedef struct cb_stereo_view_settings
    {
        uint32_t mode_id; /* Zero if the device does not report saved settings. */
        float focal_px;
        float principal; /* cy for perspective; cx for cylindrical. */
        float vertical_fov_deg;
    } cb_stereo_view_settings;
    typedef struct cb_stereo_status
    {
        uint32_t flags;
        int32_t error;
        uint32_t mode_id;
        float focal_px;
        uint32_t mode_count;
        char message[256];
        uint32_t projection;
        float vertical_fov_deg;
        float cy; /* Principal point Y in rectified output pixels; may lie outside the image. */
        float maximum_disparity; /* Reported network range in pixels, zero if not reported. */
        float cx; /* Horizontal principal point; explicitly reported since status v7. */
        cb_stereo_view_settings saved_views[2]; /* Projection-indexed; status v8. */
    } cb_stereo_status;
/* Version 3 adds projection metadata; v2/v3 use binary16 pixel disparity. */
#define CB_DISPARITY_FRAME_VERSION 3u
    enum cb_projection
    {
        CB_PERSPECTIVE = 0,
        CB_CYLINDRICAL = 1
    };
    enum cb_disparity_format
    {
        CB_DISPARITY_FP16 = 1
    };
    /* Shared metadata for a paired FP16 disparity + rectified left RGB565 frame.
       Both planes have width*height pixels, identical rectification/cropping,
       and the same frame_id, timestamp and camera parameters below. */
    typedef struct cb_disparity
    {
        uint32_t generation;
        uint64_t frame_id;
        /* Board CLOCK_MONOTONIC, nanoseconds, at the source left image's optical
           exposure midpoint. Identical to timestamp_monotonic_ns in the matching
           UVC H.264 metadata; not inference completion or host arrival time.
           Rectification/cropping and depth reconstruction preserve this timestamp.
           frame_id is a disparity-stream ID, not the UVC sensor sequence. */
        uint64_t timestamp_monotonic_ns;
        uint32_t mode_id, width, height;
        float focal_px, cx, cy, baseline_metres;
        uint32_t disparity_format; /* CB_DISPARITY_FP16 */
        uint32_t projection;
        float fy, vertical_fov_deg; /* fy: pixels/radian for cylindrical; pixels otherwise */
    } cb_disparity;
    /* Stereo defaults off. Enable caps the camera at the selected mode's max_fps
       (persisted); lower camera frame rates are preserved.
       Configure while disabled; focal_px is finite, positive, in output pixels.
       Choices are read from the board, never inferred from model filenames.
       Requests are asynchronous; completion uses EVENT_RESULT and STEREO_STATUS. */
    int cb_request_stereo_status(cb_t *, uint64_t request_id);
    int cb_set_disparity_enabled(cb_t *, int enable, uint64_t request_id);
    /* Runtime-only visibility/occlusion filter. Defaults to enabled after boot.
       Does not write EEPROM or restart inference. Completion and actual state
       are returned through RESULT and STEREO_STATUS events. */
    int cb_set_disparity_filter_enabled(cb_t *, int enable, uint64_t request_id);
    int cb_set_disparity_config(cb_t *, uint32_t mode_id, float focal_px, uint64_t request_id);
    /* Extended configuration: choose a mode/projection advertised by the device.
       The board validates its supported FOV. Stop SLAM and disable disparity before changing.
       Legacy set_disparity_config selects perspective and preserves its API. */
    int cb_set_disparity_config_ex(cb_t *, uint32_t mode_id, float focal_px, uint32_t projection,
                                   float vertical_fov_deg, uint64_t request_id);
    /* Explicit output principal point. Legacy configuration APIs reset cy to
       (output_height - 1) / 2. In cylindrical mode the board centres Y and
       uses cx instead. Configure while stereo/SLAM is disabled. */
    int cb_set_disparity_config_with_cy(cb_t *, uint32_t mode_id, float focal_px,
                                       uint32_t projection, float vertical_fov_deg,
                                       float cy, uint64_t request_id);
    /* Cylindrical principal point X. Y remains at the angular image centre.
       Perspective configurations use the with_cy API. Values are in the
       unrotated rectified output grid, before Viewer display rotation. */
    int cb_set_disparity_config_with_cx(cb_t *, uint32_t mode_id, float focal_px,
                                       uint32_t projection, float vertical_fov_deg,
                                       float cx, uint64_t request_id);

    enum cb_disparity_config_fields
    {
        CB_DISPARITY_CFG_MODE = 1u << 0,
        CB_DISPARITY_CFG_FOCAL = 1u << 1,
        CB_DISPARITY_CFG_PROJECTION = 1u << 2,
        CB_DISPARITY_CFG_VERTICAL_FOV = 1u << 3,
        CB_DISPARITY_CFG_CY = 1u << 4,
        CB_DISPARITY_CFG_CX = 1u << 5
    };

    typedef struct cb_disparity_config
    {
        uint32_t struct_size;
        uint64_t field_mask;
        uint32_t mode_id;
        float focal_px;
        uint32_t projection;
        float vertical_fov_deg;
        float cy;
        float cx;
        uint32_t reserved[8];
    } cb_disparity_config;

    int cb_set_disparity_config_v2(cb_t *, const cb_disparity_config *config,
                                   uint64_t request_id);
    /* Reconstruct optical-camera XYZ metres from a disparity value in pixels.
       Cylindrical: rho=fx*B/d, X=(u-cx)*rho/fx, Y=rho*sin(theta),
       Z=rho*cos(theta), theta=(v-cy)/fy. Returns -EINVAL for invalid input. */
    int cb_disparity_to_point(const cb_disparity *, float u, float v, float disparity_px,
                              float xyz[3]);
    /* Metadata contains mode_count, without a fixed-size mode array.
       Decode modes into caller-owned storage. With modes=NULL or insufficient
       capacity, *count receives the required count and -ENOSPC is returned.
       On success *count is the decoded count. Payload lifetime is unchanged. */
    int cb_decode_stereo_status(const uint8_t *, size_t, cb_stereo_status *);
    int cb_decode_stereo_modes(const uint8_t *, size_t, cb_stereo_mode *modes, size_t *count);
    /* EVENT_DISPARITY is delivered on a separate latest-frame worker. It can
       overlap other SDK callbacks. Payload pointers expire on callback return.
       Decoder returns two LE byte planes: FP16 disparity (0 invalid),
       then rectified, same-frame RGB565 color. For cylindrical projection,
       focal*baseline/d is the cylinder radius, not optical-axis depth.
       Use cb_disparity_to_point() for either projection.
       The decoded timestamp identifies that source image on the board clock.
       Coordinates: +X right, +Y down, +Z forward in rectified left camera. */
    int cb_decode_disparity(const uint8_t *, size_t, cb_disparity *, const uint8_t **disparity_le,
                            const uint8_t **rgb565_le);
    /* Convert an IEEE-754 binary16 bit pattern to float, including subnormals,
       signed zero, infinities and NaNs. No CPU FP16 support is required.
       Decode disparity with this function before computing depth; skip values
       that are not finite and positive. */
    float cb_fp16_to_float(uint16_t bits);
    /* Single-call, thread-safe acquisition of both planes from one complete frame.
       The SDK holds that immutable frame throughout both copies; a new arrival
       cannot pair disparity from one frame with RGB from another. RGB is produced
       on the board from the rectified left image, independently of raw UVC preview.
       Output planes use native-endian uint16 elements. Disparity
       elements hold FP16 bit patterns, not integer pixel values; use
       cb_fp16_to_float(). RGB565 elements retain their usual bit layout.
       after_id=0 accepts any latest frame. -EAGAIN if no newer frame; -ENOSPC fills metadata
       so callers can allocate width*height elements per plane. Both buffers are
       required; neither is copied if either is missing or too small. Capacities
       are element counts, not byte counts. No IMU-thread work. */
    int cb_get_disparity(cb_t *, uint64_t after_id, cb_disparity *, uint16_t *disparity,
                         size_t disparity_capacity, uint16_t *rgb565, size_t rgb565_capacity);

    /* A synchronized pair from the current rectification grid. This stream
       alone requests neither stereo inference nor UVC. Select a format after
       connecting. Completion arrives as CB_EVENT_RESULT for the request ID.
       Disable with CB_RECTIFIED_OFF. Requires CB_CAP_RECTIFIED_STEREO. */
    enum cb_rectified_format
    {
        CB_RECTIFIED_OFF = 0,
        CB_RECTIFIED_GRAY8 = 1,
        CB_RECTIFIED_RGB24 = 3
    };
    typedef struct cb_rectified_stereo
    {
        uint64_t frame_id; /* Stereo stream ID, independent of the UVC sensor sequence. */
        uint64_t timestamp_monotonic_ns; /* Left exposure midpoint, same clock as IMU. */
        uint32_t generation, format, width, height, stride, eye_bytes;
        uint32_t projection; /* 0 perspective, 1 cylindrical about X */
        float fx, fy, cx, cy, baseline_m, vertical_fov; /* FOV in degrees, 0 for perspective. */
        /* Row-major rigid transforms from each rectified camera to the IMU, metres. */
        double body_from_left[16], body_from_right[16];
    } cb_rectified_stereo;
    int cb_set_rectified_stereo(cb_t *, enum cb_rectified_format format, uint64_t request_id);

    /* Read the newest complete pair. after_id=0 accepts any frame. Reset it
       on reconnect or stream restart. Wait for a successful CB_EVENT_RESULT
       before reading after a format change. -EAGAIN: no newer pair. -ENOSPC: info
       filled, neither image copied. Use separate buffers of eye_bytes bytes.
       Pixels are packed row by row, RGB24 is interleaved R,G,B. */
    int cb_get_rectified_stereo(cb_t *, uint64_t after_id, cb_rectified_stereo *info,
                                uint8_t *left, size_t left_capacity,
                                uint8_t *right, size_t right_capacity);
    /* Optional zero-copy views of CB_EVENT_RECTIFIED_STEREO. They expire on
       return from the event handler. Either plane pointer may be NULL. */
    int cb_decode_rectified_stereo(const uint8_t *payload, size_t size, cb_rectified_stereo *info,
                                   const uint8_t **left, const uint8_t **right);

    /* SLAM uses the same SDK bulk connection; the user's ACM remains free.
       Commands are asynchronous: inspect state.last_result in get_json/poll_json
       for board acceptance/completion and errors. The map name is fixed for
       each run. Map mode and processing can change independently.
       Dense reconstruction blocks USB SDK IMU upload; LOCAL and internal VIO
       IMU remain active. Sparse mode does not request the depth network.
       START may automatically apply the map's camera configuration. Command and
       subscription APIs return -ENOTCONN until the SLAM handshake is ready;
       a zero return means queued, not completed. Commands are not replayed after
       reconnect. */
    enum cb_slam_map_mode
    {
        CB_SLAM_NEW = 0,
        CB_SLAM_RESUME = 1,
        CB_SLAM_LOCALIZATION = 2
    };
    typedef struct cb_slam_options
    {
        const char *map_name;
        uint32_t map_mode;
        int dense_reconstruction;
    } cb_slam_options;
    int cb_slam_start(cb_t *, const cb_slam_options *);
    /* Startup only. 1 = HFNet (same as cb_slam_start), 0 = CPU FAST/LK
       and ORB vocabulary. Use the same selection to reopen a map. Dense
       stereo may still use the NPU. A legacy service returns -ENOTSUP for 0. */
    int cb_slam_start_with_hfnet(cb_t *, const cb_slam_options *, int use_hfnet);
    int cb_slam_stop(cb_t *);
    /* Requires runtime_map_save. Save pending mapping work without stopping
       SLAM or changing the map mode. Observe map_saving, map_save_count and
       last_result in SLAM JSON. STOP still saves any later updates. */
    int cb_slam_save_map(cb_t *);
    /* Requires runtime_map_mode. Switch the active map to CB_SLAM_LOCALIZATION
       or CB_SLAM_RESUME. VIO, run_id and epoch are preserved. Resume waits for
       alignment on an unlocalized map. STOP saves prior mapping work even if
       the final mode is localization. Observe map_mode_pending, map_mode,
       map_pending_save and last_result in SLAM JSON. */
    int cb_slam_set_map_mode(cb_t *, uint32_t map_mode);
    /* Set defaults while idle, or switch processing during a run without
       resetting VIO or discarding the map. Disabling the backend also disables
       dense reconstruction. Re-enabling resumes the retained backend/map.
       Completion and applied backend_enabled/dense_reconstruction flags are
       reported asynchronously in SLAM JSON. USB IMU policy also applies when
       enabling dense reconstruction during a run; LOCAL IMU is unaffected. */
    int cb_slam_set_processing(cb_t *, int backend_enabled, int dense_reconstruction);
    /* Elevator motion estimation is disabled by default. Set the idle default
       or switch it during a run without restarting SLAM. Disabling composes
       accumulated cabin motion into ordinary VIO and resumes mapping.
       Completion, elevator_enabled and elevator_options_pending are reported
       asynchronously in SLAM JSON; zero means queued, not completed. */
    int cb_slam_set_elevator(cb_t *, int enabled);
    int cb_slam_refresh_maps(cb_t *);
    int cb_slam_subscribe(cb_t *, int preview, int map);
    /* USB: nonzero during dense SLAM, and enabling IMU returns -EBUSY.
       LOCAL: always zero; dense reconstruction does not limit IMU delivery. */
    int cb_slam_imu_upload_blocked(cb_t *);
    typedef struct cb_slam_pose
    {
        uint64_t run_id, timestamp_monotonic_ns, frame_id;
        uint32_t epoch;
        float position[3], quaternion_xyzw[4], velocity[3];
    } cb_slam_pose;
    typedef void (*cb_slam_pose_callback)(const cb_slam_pose *pose, void *user);
    /* Register one callback per handle. Subscribes automatically, including after
       reconnect. Only new valid poses are delivered, serially on the SLAM worker.
       Copy *pose before returning and keep the callback short. Do not call cb_close
       from a callback. Pass NULL to unregister. Replacing or removing a callback
       from an application thread waits for any previous invocation to finish.
       A callback may unregister itself. This does not stop SLAM or clear the cache. */
    int cb_slam_set_pose_callback(cb_t *, cb_slam_pose_callback callback, void *user);
    /* Latest valid pose, map frame / Hamilton XYZW. Updated at 200 Hz after
       initialization (and map alignment in resume/localization). With multi-client
       board firmware, each LOCAL or USB handle subscribes independently on first
       read. Pose reads do not acquire control or require cb_slam_subscribe().
       Reads are non-consuming. Compare timestamp_monotonic_ns when polling.
       Returns -EAGAIN before a valid pose or while disconnected. */
    int cb_slam_get_pose(cb_t *, cb_slam_pose *);
    /* JSON contains state, pose, descriptors and map_catalog. get_json does not
       consume updates. poll_json additionally returns images and incremental
       map_delta: reset + upsert/pose/erase by keyframe id. Apply each poll once;
       use exactly one consumer per host. Point payload xyzrgb16 is base64 LE
       float32 XYZ + RGB888 + pad in each keyframe's IMU frame; pose transforms
       it into map coordinates. Each upsert's clouds.dense / clouds.sparse
       fields carry independent layers using the same point layout. An omitted
       layer retains its data; count zero clears it. Reconstruction settings do
       not change layer membership. The board must support map_layers_v1.
       Both APIs allocate *out_json; free it with cb_slam_free_json(). */
    int cb_slam_get_json(cb_t *, char **out_json);
    int cb_slam_poll_json(cb_t *, char **out_json);
    void cb_slam_free_json(char *);
    int cb_slam_clear_view(cb_t *);

    /* The returned cb_t owns asynchronous SDK workers. Callbacks on different
       workers may overlap and must return quickly. Payload
       pointers are valid only until the callback returns; copy data if it must be
       retained. Opening starts discovery/reconnection and may succeed before the
       service/device is ready. cb_close joins all SDK workers. Call it from an
       application thread, never from an SDK callback. */
    const char *cb_sdk_version(void);
    void cb_sdk_version_numbers(int *major, int *minor, int *patch);

    enum cb_backend_type
    {
        CB_BACKEND_UNKNOWN = 0,
        CB_BACKEND_USB = 1,
        CB_BACKEND_LOCAL = 2
    };

    enum cb_device_flags
    {
        CB_DEVICE_FLAG_HAS_CONTROL = 1u << 0,
        CB_DEVICE_FLAG_HAS_DEBUG = 1u << 1,
        CB_DEVICE_FLAG_HAS_VIDEO = 1u << 2
    };

    typedef struct cb_device_desc
    {
        uint32_t struct_size;
        uint32_t backend;
        uint16_t vendor_id;
        uint16_t product_id;
        uint8_t bus_number;
        uint8_t device_address;
        uint16_t flags;
        char id[128];
        char serial[128];
        char product[128];
        char location[128];
        uint32_t reserved[8];
    } cb_device_desc;

    int cb_enumerate_devices(cb_device_desc *out_devices, size_t *inout_count);

    typedef struct cb_open_options
    {
        uint32_t struct_size;
        uint32_t flags;
        const char *device_id;
        const char *control_port;
        uint32_t control_baudrate;
        uint16_t vendor_id;
        uint16_t product_id;
        cb_event_callback callback;
        void *user;
        uint64_t reserved[4];
    } cb_open_options;

    enum cb_video_open_flags
    {
        /* Prefer H.264, and allow older USB cameras to supply MJPEG. */
        CB_VIDEO_ALLOW_MJPEG = 1u
    };
    typedef struct cb_video_open_options
    {
        uint32_t struct_size;
        uint32_t flags;
        const char *device_id;
        const cb_t *host;
        uint32_t preferred_width;
        uint32_t preferred_height;
        uint16_t vendor_id;
        uint16_t product_id;
        cb_video_frame_callback callback;
        void *user;
        uint64_t reserved[4];
    } cb_video_open_options;

    typedef struct cb_device_info
    {
        uint32_t struct_size;
        uint32_t backend;
        uint8_t protocol_major;
        uint8_t protocol_minor;
        uint16_t reserved0;
        uint32_t capabilities;
        uint32_t imu_odr_hz;
        uint32_t video_width;
        uint32_t video_height;
        uint32_t default_fps;
        char device_id[128];
        char serial[128];
        char product_name[128];
        char board_name[64];
        uint32_t reserved[8];
        /* Version of the last successful OTA package, empty if unavailable.
           Independent of the SDK and control protocol versions. */
        char ota_version[49];
    } cb_device_info;

    int cb_open(const cb_config *config, cb_t **out_host);
    int cb_open_ex(const cb_open_options *options, cb_t **out_host);
    void cb_close(cb_t *host);
    int cb_connected(const cb_t *host);

    /* One ordered byte stream per SDK connection, using the camera's local
       passthrough service. Open after connecting, outside SDK callbacks.
       A reader and a writer may run concurrently. Positive counts can be
       short. Read returns 0 on timeout. Errors are negative errno values.
       A write timeout invalidates the stream because delivery is unknown.
       Close wakes waiters. Finish all calls before releasing the camera. */
    int cb_passthrough_open(cb_t *host, uint32_t timeout_ms);
    int cb_passthrough_read(cb_t *host, uint8_t *data, size_t capacity, uint32_t timeout_ms);
    int cb_passthrough_write(cb_t *host, const uint8_t *data, size_t size, uint32_t timeout_ms);
    int cb_passthrough_close(cb_t *host);
    /* Re-send the non-blocking HELLO/CAPS probe.  This is useful when the USB
       gadget or the board-side service became ready after the desktop app. */
    int cb_refresh_connection(cb_t *host);
    /* Generate an opaque request ID. New SDK instances use different initial
       values so queued replies from a previous connection cannot match it. */
    uint64_t cb_next_request_id(cb_t *host);

    int cb_video_open(const cb_video_config *config, cb_video_t **out_uvc);
    int cb_video_open_ex(const cb_video_open_options *options, cb_video_t **out_uvc);
    int cb_video_start(cb_video_t *uvc, char *error, size_t error_capacity);
    void cb_video_stop(cb_video_t *uvc);
    void cb_video_close(cb_video_t *uvc);
    int cb_video_running(const cb_video_t *uvc);

    int cb_request_metrics(cb_t *host, uint64_t request_id);
    /* Read actual board state and board-provided frame-rate options. Also sent
       automatically after HELLO; the callback receives EVENT_DEVICE_CONFIG. */
    int cb_request_device_config(cb_t *host, uint64_t request_id);
    /* Query/copy advertised rates with caller-owned storage, as for stereo modes. */
    int cb_decode_frame_rates(const uint8_t *, size_t, uint32_t *rates, size_t *count);
    int cb_decode_device_config(const uint8_t *payload, size_t payload_size,
                                cb_device_config *out_config);
    int cb_set_imu_output(cb_t *host, int enable, uint64_t request_id);
    int cb_set_frame_rate(cb_t *host, uint32_t fps, uint64_t request_id);
    /* Update the debug terminal size. USB sends the request to ttyGS0 on the
       board; LOCAL updates the calling SDK object's private shell PTY. */
    int cb_set_terminal_size(cb_t *host, uint16_t cols, uint16_t rows, uint64_t request_id);

    /* The debug interface is intentionally independent from the binary
       control bulk interface. `port` is optional and may be "gser.0"/"bulk0";
       baudrate is ignored. LOCAL opens a private shell PTY with the calling
       user's privileges, without accessing either USB debug or user ACM. */
    int cb_debug_open(cb_t *host, const char *port, uint32_t baudrate);
    void cb_debug_close(cb_t *host);
    int cb_debug_write(cb_t *host, const uint8_t *data, size_t size);
    /* Returns bytes read, 0 on timeout/closed debug channel, or a negative error.
       timeout_ms: 0 polls, positive waits up to that duration, negative waits
       until bytes arrive or the channel/SDK is closed. */
    int cb_debug_read(cb_t *host, uint8_t *data, size_t size, int timeout_ms);

    /* Returns the selected logical transport: bulk-control/bulk-debug for USB;
       local-control/local-debug for LOCAL. These are not COM device paths. */
    int cb_get_control_port(const cb_t *host, char *out, size_t capacity);
    int cb_get_debug_port(const cb_t *host, char *out, size_t capacity);

    /* Copies the selected camera's product name as NUL-terminated UTF-8.
       USB reads its product descriptor; LOCAL reads the gadget product setting.
       Returns its byte length excluding NUL, -ENOENT if no name is available,
       -ENOSPC if capacity cannot hold the full name and NUL, or -EINVAL for
       invalid arguments. No USB I/O is performed by this getter. The cached name
       is refreshed on connection and cleared on disconnect. */
    int cb_get_device_name(const cb_t *host, char *out, size_t capacity);
    int cb_get_device_id(const cb_t *host, char *out, size_t capacity);
    int cb_get_device_serial(const cb_t *host, char *out, size_t capacity);
    int cb_get_device_info(const cb_t *host, cb_device_info *out_info);

    /* Copies the latest JSON metrics/status into caller-owned storage. */
    int cb_get_metrics_json(const cb_t *host, char *out, size_t capacity);
    int cb_get_last_error(const cb_t *host, char *out, size_t capacity);

    /* Decode one board IMU_BATCH payload (the event callback supplies the payload
       bytes). Returns 0 on success and -EINVAL/-ENOSPC on malformed input. */
    int cb_decode_imu_batch(const uint8_t *payload, size_t payload_size, cb_imu_sample *out_samples,
                            size_t *inout_sample_count);

    /* Decode one board FRAME_META payload. */
    int cb_decode_frame_meta(const uint8_t *payload, size_t payload_size, cb_frame_meta *out_frames,
                             size_t *inout_frame_count);

#ifdef __cplusplus
}
#endif

#endif
