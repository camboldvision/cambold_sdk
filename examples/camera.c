/* SPDX-License-Identifier: Apache-2.0 */
/* This exact source builds for a USB host and for an on-camera application. */
#include "cb_sdk.h"
#include <errno.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#endif

static volatile sig_atomic_t running = 1;
static _Atomic uint64_t shutdown_request = 0;
static _Atomic int shutdown_complete = 0;
static void interrupt(int signal_number)
{
    (void)signal_number;
    running = 0;
}

static void on_event(const cb_event *event, void *user)
{
    (void)user;
    switch (event->type)
    {
    case CB_EVENT_CONNECTED:
        puts("Camera connected");
        break;
    case CB_EVENT_DISCONNECTED:
        puts("Camera disconnected");
        break;
    case CB_EVENT_DEVICE_CONFIG:
    {
        cb_device_config config;
        if (cb_decode_device_config(event->payload, event->payload_size, &config) == 0)
        {
            printf("Frame rate: %u; options:", config.frame_rate);
            if (config.frame_rate_count > SIZE_MAX / sizeof(uint32_t)) break;
            uint32_t *rates = (uint32_t *)malloc((size_t)config.frame_rate_count * sizeof(uint32_t));
            size_t count = config.frame_rate_count;
            if (!cb_decode_frame_rates(event->payload, event->payload_size, rates, &count))
                for (size_t i = 0; i < count; ++i)
                    printf(" %u", rates[i]);
            free(rates);
            putchar('\n');
        }
        break;
    }
    case CB_EVENT_STEREO_STATUS:
    {
        cb_stereo_status status;
        if (!cb_decode_stereo_status(event->payload, event->payload_size, &status))
        {
            size_t count = status.mode_count;
            if (count > SIZE_MAX / sizeof(cb_stereo_mode)) break;
            cb_stereo_mode *modes = (cb_stereo_mode *)malloc(count * sizeof(cb_stereo_mode));
            if (!cb_decode_stereo_modes(event->payload, event->payload_size, modes, &count))
                for (size_t i = 0; i < count; ++i)
                    printf("Stereo mode %u: %ux%u, max %u fps, range %.1f px\n", modes[i].id,
                           modes[i].width, modes[i].height, modes[i].max_fps, status.maximum_disparity);
            free(modes);
        }
        break;
    }
    case CB_EVENT_IMU_BATCH:
    {
        cb_imu_sample samples[32];
        size_t count = 32;
        if (cb_decode_imu_batch(event->payload, event->payload_size, samples, &count) == 0 && count)
            printf("IMU: %zu samples, last timestamp: %llu ns\n", count,
                   (unsigned long long)samples[count - 1].timestamp_monotonic_ns);
        break;
    }
    case CB_EVENT_RESULT:
        if (event->request_id == atomic_load(&shutdown_request))
            atomic_store(&shutdown_complete, 1);
        if (event->result)
            fprintf(stderr, "Request %llu: %d %s\n", (unsigned long long)event->request_id,
                    event->result, event->text ? event->text : "");
        break;
    case CB_EVENT_ERROR:
        fprintf(stderr, "%s\n", event->text ? event->text : "Camera I/O error");
        break;
    default:
        break;
    }
}

static double monotonic_seconds(void)
{
#ifdef _WIN32
    LARGE_INTEGER frequency, counter;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&counter);
    return (double)counter.QuadPart / (double)frequency.QuadPart;
#else
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (double)now.tv_sec + (double)now.tv_nsec * 1e-9;
#endif
}

static void on_pose(const cb_slam_pose *pose, void *user)
{
    /* The SLAM worker is the only writer. Print once per 200 received poses. */
    unsigned *count = user;
    if ((*count)++ % 200 == 0)
        printf("Pose %llu ns, position (m): %.4f %.4f %.4f\n",
               (unsigned long long)pose->timestamp_monotonic_ns,
               pose->position[0], pose->position[1], pose->position[2]);
}

static void on_video(const cb_video_frame *frame, void *user)
{
    (void)user;
    printf("H.264 %ux%u: %zu bytes, timestamp: %llu ns, exposure L/R: %u/%u us\n", frame->width,
           frame->height, frame->h264_size, (unsigned long long)frame->timestamp_monotonic_ns,
           frame->exposure_us[0], frame->exposure_us[1]);
}

int main(int argc, char **argv)
{
    /* Optional duration makes the same example useful for deployment checks.
       Zero means run until Ctrl+C. IMU/depth remain off unless requested. */
    const unsigned duration = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 10) : 0;
    const int imu = argc > 2 && atoi(argv[2]);
    const int video = argc > 3 && atoi(argv[3]);
    const int depth = argc > 4 && atoi(argv[4]);
    const int format = argc > 5 ? atoi(argv[5]) : CB_RECTIFIED_OFF;
    const int poses = argc > 6 && atoi(argv[6]);
    unsigned pose_count = 0;
    if (format != CB_RECTIFIED_OFF && format != CB_RECTIFIED_GRAY8 && format != CB_RECTIFIED_RGB24)
    {
        fprintf(stderr, "Rectified format must be 0 (off), 1 (GRAY8) or 3 (RGB24)\n");
        return 1;
    }
    uint64_t last_pair_id = 0;
    size_t eye_capacity = 0;
    uint8_t *eyes = NULL;
    cb_config config = {0};
    cb_t *camera = NULL;
    config.callback = on_event;
    if (cb_open(&config, &camera))
        return 1;
    if (poses && cb_slam_set_pose_callback(camera, on_pose, &pose_count))
    {
        fprintf(stderr, "Cannot register SLAM pose callback\n");
        cb_close(camera);
        return 1;
    }
    signal(SIGINT, interrupt);
    signal(SIGTERM, interrupt);
    const time_t start = time(NULL);
    int initialized = 0;
    uint64_t last_depth_id = 0;
    cb_video_t *stream = NULL;
    uint16_t *disparity = NULL, *rgb = NULL;
    size_t depth_capacity = 0;
    unsigned depth_count = 0;
    uint64_t first_depth_timestamp = 0, final_depth_timestamp = 0;
    double first_depth_received = 0, final_depth_received = 0;
    while (running && (!duration || (unsigned)(time(NULL) - start) < duration))
    {
        if (cb_connected(camera) && !initialized)
        {
            char name[512] = {0};
            if (cb_get_device_name(camera, name, sizeof(name)) >= 0)
                puts(name);
            cb_request_metrics(camera, cb_next_request_id(camera));
            if (imu)
                cb_set_imu_output(camera, 1, cb_next_request_id(camera));
            if (depth)
                cb_set_disparity_enabled(camera, 1, cb_next_request_id(camera));
            if (format)
            {
                int rc = cb_set_rectified_stereo(camera, (enum cb_rectified_format)format,
                                                  cb_next_request_id(camera));
                if (rc)
                    fprintf(stderr, "Rectified stereo request failed (%d)\n", rc);
            }
            if (video)
            {
                cb_video_config options = {on_video, NULL};
                char error[256];
                if (!cb_video_open(&options, &stream) &&
                    cb_video_start(stream, error, sizeof(error)))
                    fprintf(stderr, "Video: %s\n", error);
            }
            initialized = 1;
        }
        if (!cb_connected(camera))
        {
            initialized = 0;
            last_depth_id = 0;
            last_pair_id = 0;
            cb_video_close(stream);
            stream = NULL;
        }
        if (format && initialized)
        {
            cb_rectified_stereo pair;
            int rc = cb_get_rectified_stereo(camera, last_pair_id, &pair, eyes, eye_capacity,
                                             eyes ? eyes + eye_capacity : NULL, eye_capacity);
            if (rc == -ENOSPC)
            {
                size_t needed = pair.eye_bytes;
                if (!needed || needed > SIZE_MAX / 2)
                    break;
                uint8_t *next = (uint8_t *)realloc(eyes, 2 * needed);
                if (!next)
                    break;
                eyes = next;
                eye_capacity = needed;
                rc = cb_get_rectified_stereo(camera, last_pair_id, &pair, eyes, eye_capacity,
                                             eyes + eye_capacity, eye_capacity);
            }
            if (!rc)
            {
                last_pair_id = pair.frame_id;
                printf("Rectified %s %ux%u id=%llu timestamp=%llu ns baseline=%.6f m\n",
                       pair.format == CB_RECTIFIED_GRAY8 ? "GRAY8" : "RGB24", pair.width, pair.height,
                       (unsigned long long)pair.frame_id, (unsigned long long)pair.timestamp_monotonic_ns,
                       pair.baseline_m);
            }
        }
        if (depth)
        {
            cb_disparity info;
            int result = cb_get_disparity(camera, last_depth_id, &info, disparity, depth_capacity,
                                          rgb, depth_capacity);
            if (result == -ENOSPC)
            {
                if (!info.height || info.width > SIZE_MAX / sizeof(uint16_t) / info.height)
                    break;
                const size_t needed = (size_t)info.width * info.height;
                uint16_t *new_disparity = (uint16_t *)malloc(needed * sizeof(uint16_t));
                uint16_t *new_rgb = (uint16_t *)malloc(needed * sizeof(uint16_t));
                if (!new_disparity || !new_rgb)
                {
                    free(new_disparity); free(new_rgb);
                    break;
                }
                free(disparity); free(rgb);
                disparity = new_disparity; rgb = new_rgb; depth_capacity = needed;
                result = cb_get_disparity(camera, last_depth_id, &info, disparity, depth_capacity,
                                          rgb, depth_capacity);
            }
            if (!result)
            {
                last_depth_id = info.frame_id;
                const double received = monotonic_seconds();
                if (!depth_count) {
                    first_depth_timestamp = info.timestamp_monotonic_ns;
                    first_depth_received = received;
                }
                final_depth_timestamp = info.timestamp_monotonic_ns;
                final_depth_received = received;
                ++depth_count;
                printf("Depth %ux%u, timestamp: %llu ns\n", info.width, info.height,
                       (unsigned long long)info.timestamp_monotonic_ns);
            }
        }
        /* Standard C sleep is intentionally outside callbacks. */
#ifdef _WIN32
        Sleep(20);
#else
        struct timespec delay = {0, 20000000};
        nanosleep(&delay, NULL);
#endif
    }
    if (poses)
    {
        cb_slam_set_pose_callback(camera, NULL, NULL);
        printf("SLAM poses received: %u\n", pose_count);
    }
    free(eyes);
    if (format && cb_connected(camera))
        cb_set_rectified_stereo(camera, CB_RECTIFIED_OFF, cb_next_request_id(camera));
    if (depth && cb_connected(camera))
    {
        const uint64_t request = cb_next_request_id(camera);
        atomic_store(&shutdown_request, request);
        if (!cb_set_disparity_enabled(camera, 0, request))
        {
            const time_t deadline = time(NULL) + 3;
            while (!atomic_load(&shutdown_complete) && cb_connected(camera) && time(NULL) < deadline)
            {
#ifdef _WIN32
                Sleep(20);
#else
                struct timespec delay = {0, 20000000};
                nanosleep(&delay, NULL);
#endif
            }
        }
    }
    if (depth_count > 1 && final_depth_timestamp > first_depth_timestamp &&
        final_depth_received > first_depth_received)
        printf("DEPTH_SUMMARY frames=%u capture_fps=%.3f delivered_fps=%.3f\n", depth_count,
               (depth_count - 1) * 1e9 / (double)(final_depth_timestamp - first_depth_timestamp),
               (depth_count - 1) / (final_depth_received - first_depth_received));
    free(disparity);
    free(rgb);
    cb_video_close(stream);
    cb_close(camera);
    return 0;
}
