/* SPDX-License-Identifier: Apache-2.0 */

#include "cb_native_video.hpp"
#include "cb_internal.h"
#include "cb_sdk.h"

#include <cerrno>
#include <cstring>
#include <memory>
#include <new>
#include <string>

struct cb_video
{
    cb_video_frame_callback callback = nullptr;
    void *user = nullptr;
    std::unique_ptr<CbVideoSession> session;
};

static void copy_error(char *out, size_t capacity, const std::string &error)
{
    if (!out || capacity == 0)
        return;
    const size_t count = error.size() < capacity - 1 ? error.size() : capacity - 1;
    std::memcpy(out, error.data(), count);
    out[count] = '\0';
}

static int video_open_impl(cb_video_frame_callback callback, void *user,
                           const CbVideoSession::Options &options, cb_video_t **out_uvc)
{
    if (!out_uvc)
        return -EINVAL;
    *out_uvc = nullptr;
    try
    {
        auto owner = std::make_unique<cb_video>();
        auto *uvc = owner.get();
        uvc->callback = callback;
        uvc->user = user;
        uvc->session = std::make_unique<CbVideoSession>(
            [uvc](const CbVideoSession::Frame &source)
            {
                if (!uvc->callback)
                    return;
                cb_video_frame frame{};
                frame.h264 = source.h264;
                frame.h264_size = source.h264_size;
                frame.jpeg = source.jpeg;
                frame.jpeg_size = source.jpeg_size;
                frame.sequence = source.sequence;
                frame.timestamp_monotonic_ns = source.timestamp_ns;
                frame.width = source.width;
                frame.height = source.height;
                frame.flags = source.flags;
                frame.exposure_us[0] = source.exposure_us[0];
                frame.exposure_us[1] = source.exposure_us[1];
                uvc->callback(&frame, uvc->user);
            },
            options);
        *out_uvc = owner.release();
        return 0;
    }
    catch (const std::bad_alloc &)
    {
        return -ENOMEM;
    }
    catch (...)
    {
        return -EIO;
    }
}

int cb_video_open(const cb_video_config *config, cb_video_t **out_uvc)
{
    CbVideoSession::Options options;
    return video_open_impl(config ? config->callback : nullptr, config ? config->user : nullptr,
                           options, out_uvc);
}

int cb_video_open_ex(const cb_video_open_options *options, cb_video_t **out_uvc)
{
    const size_t min_size = offsetof(cb_video_open_options, user) + sizeof(void *);
    if (!options || !out_uvc || options->struct_size < min_size)
        return -EINVAL;
    CbVideoSession::Options session_options;
    session_options.allow_mjpeg = (options->flags & CB_VIDEO_ALLOW_MJPEG) != 0;
    if (options->device_id && options->device_id[0] != '\0')
    {
        session_options.device_id = options->device_id;
    }
    else if (options->host)
    {
        char id_buf[128]{};
        if (cb_internal_copy_device_id(options->host, id_buf, sizeof(id_buf)) > 0)
            session_options.device_id = id_buf;
        else if (cb_internal_copy_device_serial(options->host, id_buf, sizeof(id_buf)) > 0)
            session_options.device_id = id_buf;
    }
    session_options.preferred_width = options->preferred_width;
    session_options.preferred_height = options->preferred_height;
    session_options.vendor_id = options->vendor_id;
    session_options.product_id = options->product_id;
    return video_open_impl(options->callback, options->user, session_options, out_uvc);
}

int cb_video_start(cb_video_t *uvc, char *error, size_t error_capacity)
{
    if (!uvc || !uvc->session)
        return -EINVAL;
    try
    {
        std::string message;
        if (uvc->session->start(&message))
        {
            if (error && error_capacity)
                error[0] = '\0';
            return 0;
        }
        copy_error(error, error_capacity, message);
        return -EIO;
    }
    catch (const std::bad_alloc &)
    {
        return -ENOMEM;
    }
    catch (const std::exception &e)
    {
        copy_error(error, error_capacity, e.what());
        return -EIO;
    }
    catch (...)
    {
        return -EIO;
    }
}

void cb_video_stop(cb_video_t *uvc)
{
    if (uvc && uvc->session)
        uvc->session->stop();
}

void cb_video_close(cb_video_t *uvc)
{
    if (!uvc)
        return;
    if (uvc->session)
        uvc->session->stop();
    delete uvc;
}

int cb_video_running(const cb_video_t *uvc)
{
    return uvc && uvc->session && uvc->session->running() ? 1 : 0;
}
