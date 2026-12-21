/* SPDX-License-Identifier: Apache-2.0 */
#include "cb_sdk.h"
#include "cb_internal.h"
#include "cb_protocol.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int send_empty(cb_t *host, uint16_t type, uint64_t request_id)
{
    return cb_internal_request(host, type, NULL, 0, request_id);
}

const char *cb_sdk_version(void)
{
    return CB_SDK_VERSION;
}

void cb_sdk_version_numbers(int *major, int *minor, int *patch)
{
    if (major)
        *major = CB_SDK_VERSION_MAJOR;
    if (minor)
        *minor = CB_SDK_VERSION_MINOR;
    if (patch)
        *patch = CB_SDK_VERSION_PATCH;
}

int cb_enumerate_devices(cb_device_desc *out_devices, size_t *inout_count)
{
    return cb_internal_enumerate_devices(out_devices, inout_count);
}

int cb_open(const cb_config *config, cb_t **out_host)
{
    return cb_internal_open(config, out_host);
}

int cb_open_ex(const cb_open_options *options, cb_t **out_host)
{
    return cb_internal_open_ex(options, out_host);
}

void cb_close(cb_t *host)
{
    cb_internal_close(host);
}

int cb_connected(const cb_t *host)
{
    return cb_internal_connected(host);
}

int cb_refresh_connection(cb_t *host)
{
    return cb_internal_refresh_connection(host);
}

uint64_t cb_next_request_id(cb_t *host)
{
    return cb_internal_next_request_id(host);
}

int cb_request_metrics(cb_t *host, uint64_t request_id)
{
    return send_empty(host, CB_SYSTEM_METRICS_REQ, request_id);
}

int cb_request_device_config(cb_t *host, uint64_t request_id)
{
    return send_empty(host, CB_DEVICE_CONFIG_REQ, request_id);
}

int cb_set_imu_output(cb_t *host, int enable, uint64_t request_id)
{
    const uint8_t value = enable ? 1u : 0u;
    return cb_internal_request(host, CB_IMU_STREAM_SET_REQ, &value, sizeof(value), request_id);
}

int cb_set_frame_rate(cb_t *host, uint32_t fps, uint64_t request_id)
{
    uint8_t payload[4];
    payload[0] = (uint8_t)(fps & 0xffu);
    payload[1] = (uint8_t)((fps >> 8) & 0xffu);
    payload[2] = (uint8_t)((fps >> 16) & 0xffu);
    payload[3] = (uint8_t)((fps >> 24) & 0xffu);
    return cb_internal_request(host, CB_FRAME_RATE_SET_REQ, payload, sizeof(payload), request_id);
}

int cb_set_terminal_size(cb_t *host, uint16_t cols, uint16_t rows, uint64_t request_id)
{
    uint8_t payload[4];
    payload[0] = (uint8_t)(cols & 0xffu);
    payload[1] = (uint8_t)((cols >> 8) & 0xffu);
    payload[2] = (uint8_t)(rows & 0xffu);
    payload[3] = (uint8_t)((rows >> 8) & 0xffu);
    return cb_internal_request(host, CB_TERMINAL_SIZE_SET_REQ, payload, sizeof(payload),
                               request_id);
}

int cb_debug_open(cb_t *host, const char *port, uint32_t baudrate)
{
    return cb_internal_debug_open(host, port, baudrate);
}

void cb_debug_close(cb_t *host)
{
    cb_internal_debug_close(host);
}

int cb_debug_write(cb_t *host, const uint8_t *data, size_t size)
{
    return cb_internal_debug_write(host, data, size);
}

int cb_debug_read(cb_t *host, uint8_t *data, size_t size, int timeout_ms)
{
    return cb_internal_debug_read(host, data, size, timeout_ms);
}

int cb_get_control_port(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_control_port(host, out, capacity);
}

int cb_get_debug_port(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_debug_port(host, out, capacity);
}

int cb_get_device_name(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_device_name(host, out, capacity);
}

int cb_get_device_id(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_device_id(host, out, capacity);
}

int cb_get_device_serial(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_device_serial(host, out, capacity);
}

int cb_get_device_info(const cb_t *host, cb_device_info *out_info)
{
    return cb_internal_get_device_info(host, out_info);
}

int cb_get_metrics_json(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_metrics(host, out, capacity);
}

int cb_get_last_error(const cb_t *host, char *out, size_t capacity)
{
    return cb_internal_copy_error(host, out, capacity);
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static uint64_t read_u64_le(const uint8_t *p)
{
    uint64_t value = 0;
    unsigned int i;
    for (i = 0; i < 8; ++i)
        value |= ((uint64_t)p[i]) << (8u * i);
    return value;
}

static int device_config_header_size(const uint8_t *payload, size_t payload_size, uint32_t *out_header)
{
    uint32_t version = read_u32_le(payload);
    uint32_t header = 24u;
    if (version == 0)
        return -EINVAL;
    if (version >= 2)
    {
        uint32_t advertised = read_u32_le(payload + 16);
        header = advertised ? advertised : 24u;
        if (header < 24u || header > payload_size)
            return -EINVAL;
    }
    *out_header = header;
    return 0;
}

int cb_decode_device_config(const uint8_t *payload, size_t payload_size,
                            cb_device_config *out_config)
{
    uint32_t version, header, count, i;
    if (!payload || !out_config || payload_size < 24)
        return -EINVAL;
    version = read_u32_le(payload);
    if (device_config_header_size(payload, payload_size, &header) != 0)
        return -EINVAL;
    count = read_u32_le(payload + 20);
    if (version == 1)
    {
        if ((payload_size - header) % 4u || count != (payload_size - header) / 4u)
            return -EINVAL;
    }
    else
    {
        if (count > (payload_size - header) / 4u)
            return -EINVAL;
    }
    memset(out_config, 0, sizeof(*out_config));
    out_config->valid_flags = read_u32_le(payload + 4) &
                              (CB_CONFIG_FRAME_RATE_VALID | CB_CONFIG_IMU_VALID);
    out_config->frame_rate = read_u32_le(payload + 8);
    out_config->imu_output_enabled = read_u32_le(payload + 12);
    out_config->frame_rate_count = count;
    if (out_config->imu_output_enabled > 1 ||
        ((out_config->valid_flags & CB_CONFIG_FRAME_RATE_VALID) && out_config->frame_rate == 0))
        return -EINVAL;
    for (i = 0; i < count; ++i)
    {
        if (read_u32_le(payload + header + (size_t)i * 4u) == 0)
            return -EINVAL;
    }
    return 0;
}

int cb_decode_frame_rates(const uint8_t *payload, size_t size, uint32_t *rates, size_t *count)
{
    cb_device_config config;
    uint32_t header = 24u;
    int result;
    if (!count)
        return -EINVAL;
    result = cb_decode_device_config(payload, size, &config);
    if (result)
        return result;
    if (device_config_header_size(payload, size, &header) != 0)
        return -EINVAL;
    if ((!rates && config.frame_rate_count) || *count < config.frame_rate_count)
    {
        *count = config.frame_rate_count;
        return -ENOSPC;
    }
    for (uint32_t i = 0; i < config.frame_rate_count; ++i)
        rates[i] = read_u32_le(payload + header + (size_t)i * 4u);
    *count = config.frame_rate_count;
    return 0;
}
int cb_decode_imu_batch(const uint8_t *payload, size_t payload_size, cb_imu_sample *out_samples,
                        size_t *inout_sample_count)
{
    uint32_t count, sample_size;
    size_t i;
    if (!payload || !inout_sample_count || payload_size < 8)
        return -EINVAL;
    count = read_u32_le(payload);
    sample_size = read_u32_le(payload + 4);
    if (sample_size < 56 || payload_size < 8u + (size_t)count * sample_size)
        return -EINVAL;
    if (!out_samples || *inout_sample_count < count)
    {
        *inout_sample_count = count;
        return -ENOSPC;
    }
    for (i = 0; i < count; ++i)
    {
        const uint8_t *p = payload + 8u + i * sample_size;
        uint32_t bits;
        unsigned int axis;
        out_samples[i].sequence = read_u64_le(p);
        out_samples[i].timestamp_monotonic_ns = read_u64_le(p + 8);
        for (axis = 0; axis < 3; ++axis)
        {
            memcpy(&bits, p + 16u + axis * 4u, sizeof(bits));
            memcpy(&out_samples[i].accel[axis], &bits, sizeof(bits));
            memcpy(&bits, p + 28u + axis * 4u, sizeof(bits));
            memcpy(&out_samples[i].gyro[axis], &bits, sizeof(bits));
        }
        memcpy(&bits, p + 40, sizeof(bits));
        memcpy(&out_samples[i].temperature, &bits, sizeof(bits));
        out_samples[i].flags = read_u32_le(p + 44);
    }
    *inout_sample_count = count;
    return 0;
}

int cb_decode_frame_meta(const uint8_t *payload, size_t payload_size, cb_frame_meta *out_frames,
                         size_t *inout_frame_count)
{
    uint32_t count, item_size;
    size_t i;
    if (!payload || !inout_frame_count || payload_size < 8)
        return -EINVAL;
    count = read_u32_le(payload);
    item_size = read_u32_le(payload + 4);
    if (item_size < 40 || payload_size < 8u + (size_t)count * item_size)
        return -EINVAL;
    if (!out_frames || *inout_frame_count < count)
    {
        *inout_frame_count = count;
        return -ENOSPC;
    }
    for (i = 0; i < count; ++i)
    {
        const uint8_t *p = payload + 8u + i * item_size;
        out_frames[i].sequence = read_u64_le(p);
        out_frames[i].timestamp_monotonic_ns = read_u64_le(p + 8);
        out_frames[i].payload_size = read_u32_le(p + 16);
        out_frames[i].width = read_u32_le(p + 20);
        out_frames[i].height = read_u32_le(p + 24);
        out_frames[i].stride = read_u32_le(p + 28);
        out_frames[i].format = read_u32_le(p + 32);
        out_frames[i].flags = read_u32_le(p + 36);
    }
    *inout_frame_count = count;
    return 0;
}

static float read_float_le(const uint8_t *p)
{
    uint32_t n = read_u32_le(p);
    float f;
    memcpy(&f, &n, 4);
    return f;
}
int cb_request_stereo_status(cb_t *host, uint64_t id)
{
    return send_empty(host, CB_STEREO_STATUS_REQ, id);
}
int cb_set_disparity_enabled(cb_t *host, int enabled, uint64_t id)
{
    const uint8_t b = enabled ? 1 : 0;
    return cb_internal_request(host, CB_STEREO_ENABLE_REQ, &b, 1, id);
}
int cb_set_rectified_stereo(cb_t *host, enum cb_rectified_format format, uint64_t id)
{
    if (!host || (format != CB_RECTIFIED_OFF && format != CB_RECTIFIED_GRAY8 &&
                  format != CB_RECTIFIED_RGB24))
        return -EINVAL;
    const uint32_t caps = cb_internal_capabilities(host);
    if (caps && !(caps & CB_CAP_RECTIFIED_STEREO))
        return -ENOTSUP;
    const uint8_t b = (uint8_t)format;
    return cb_internal_request(host, CB_RECTIFIED_STEREO_REQ, &b, 1, id);
}

int cb_set_disparity_filter_enabled(cb_t *host, int enabled, uint64_t id)
{
    const uint8_t b = enabled ? 1 : 0;
    return cb_internal_request(host, CB_STEREO_FILTER_SET_REQ, &b, 1, id);
}
int cb_set_disparity_config(cb_t *host, uint32_t mode, float focal, uint64_t id)
{
    uint8_t p[8];
    uint32_t bits;
    if (!mode || !isfinite(focal) || focal <= 0)
        return -EINVAL;
    memcpy(&bits, &focal, 4);
    for (int i = 0; i < 4; ++i)
    {
        p[i] = (uint8_t)(mode >> (8 * i));
        p[4 + i] = (uint8_t)(bits >> (8 * i));
    }
    return cb_internal_request(host, CB_STEREO_CONFIG_REQ, p, 8, id);
}
int cb_set_disparity_config_ex(cb_t *host, uint32_t mode, float focal, uint32_t projection,
                               float fov, uint64_t id)
{
    uint8_t p[16];
    uint32_t fields[4];
    if (!mode || !isfinite(focal) || focal <= 0 || projection > 1 || !isfinite(fov) || fov <= 0)
        return -EINVAL;
    fields[0] = mode;
    memcpy(fields + 1, &focal, 4);
    fields[2] = projection;
    memcpy(fields + 3, &fov, 4);
    for (int j = 0; j < 4; ++j)
        for (int i = 0; i < 4; ++i)
            p[4 * j + i] = (uint8_t)(fields[j] >> (8 * i));
    return cb_internal_request(host, CB_STEREO_CONFIG_REQ, p, 16, id);
}
int cb_set_disparity_config_with_cy(cb_t *host, uint32_t mode, float focal,
                                   uint32_t projection, float fov, float cy, uint64_t id)
{
    uint8_t p[20];
    uint32_t fields[5];
    if (!mode || !isfinite(focal) || focal <= 0 || projection > 1 ||
        !isfinite(fov) || fov <= 0 || !isfinite(cy))
        return -EINVAL;
    fields[0] = mode;
    memcpy(fields + 1, &focal, 4);
    fields[2] = projection;
    memcpy(fields + 3, &fov, 4);
    memcpy(fields + 4, &cy, 4);
    for (int j = 0; j < 5; ++j)
        for (int i = 0; i < 4; ++i)
            p[4 * j + i] = (uint8_t)(fields[j] >> (8 * i));
    return cb_internal_request(host, CB_STEREO_CONFIG_REQ, p, sizeof(p), id);
}
int cb_set_disparity_config_with_cx(cb_t *host, uint32_t mode, float focal,
                                   uint32_t projection, float fov, float cx, uint64_t id)
{
    uint8_t p[24];
    uint32_t fields[6];
    const float cy = NAN;
    if (!mode || !isfinite(focal) || focal <= 0 || projection > 1 ||
        !isfinite(fov) || fov <= 0 || !isfinite(cx)) return -EINVAL;
    fields[0] = mode; memcpy(fields + 1, &focal, 4); fields[2] = projection;
    memcpy(fields + 3, &fov, 4); memcpy(fields + 4, &cy, 4); memcpy(fields + 5, &cx, 4);
    for (int j = 0; j < 6; ++j)
        for (int i = 0; i < 4; ++i) p[4*j+i] = (uint8_t)(fields[j] >> (8*i));
    return cb_internal_request(host, CB_STEREO_CONFIG_REQ, p, sizeof(p), id);
}

static void write_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xffu);
    dst[1] = (uint8_t)((value >> 8) & 0xffu);
    dst[2] = (uint8_t)((value >> 16) & 0xffu);
    dst[3] = (uint8_t)((value >> 24) & 0xffu);
}

static void write_u64_le(uint8_t *dst, uint64_t value)
{
    for (unsigned int i = 0; i < 8; ++i)
        dst[i] = (uint8_t)((value >> (8u * i)) & 0xffu);
}

static void write_float_le(uint8_t *dst, float value)
{
    uint32_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    write_u32_le(dst, bits);
}

int cb_set_disparity_config_v2(cb_t *host, const cb_disparity_config *config, uint64_t id)
{
    const size_t min_size = offsetof(cb_disparity_config, cx) + sizeof(float);
    const uint64_t known_mask = CB_DISPARITY_CFG_MODE | CB_DISPARITY_CFG_FOCAL |
                                CB_DISPARITY_CFG_PROJECTION | CB_DISPARITY_CFG_VERTICAL_FOV |
                                CB_DISPARITY_CFG_CY | CB_DISPARITY_CFG_CX;
    uint64_t mask;
    uint32_t caps;
    if (!host || !config || config->struct_size < min_size)
        return -EINVAL;
    mask = config->field_mask;
    if (mask == 0 || (mask & ~known_mask) != 0)
        return -EINVAL;
    if ((mask & CB_DISPARITY_CFG_MODE) && config->mode_id == 0)
        return -EINVAL;
    if ((mask & CB_DISPARITY_CFG_FOCAL) && (!isfinite(config->focal_px) || config->focal_px <= 0))
        return -EINVAL;
    if ((mask & CB_DISPARITY_CFG_PROJECTION) && config->projection > 1)
        return -EINVAL;
    if ((mask & CB_DISPARITY_CFG_VERTICAL_FOV) &&
        (!isfinite(config->vertical_fov_deg) || config->vertical_fov_deg <= 0))
        return -EINVAL;
    if ((mask & CB_DISPARITY_CFG_CY) && !isfinite(config->cy))
        return -EINVAL;
    if ((mask & CB_DISPARITY_CFG_CX) && !isfinite(config->cx))
        return -EINVAL;

    caps = cb_internal_capabilities(host);
    if (caps & CB_CAP_EXTENSIBLE_STEREO_CONFIG)
    {
        uint8_t payload[40];
        memset(payload, 0, sizeof(payload));
        write_u32_le(payload + 0, CB_STEREO_CONFIG_V2_MAGIC);
        write_u32_le(payload + 4, 2u);
        write_u64_le(payload + 8, mask);
        write_u32_le(payload + 16, config->mode_id);
        write_float_le(payload + 20, config->focal_px);
        write_u32_le(payload + 24, config->projection);
        write_float_le(payload + 28, config->vertical_fov_deg);
        write_float_le(payload + 32, config->cy);
        write_float_le(payload + 36, config->cx);
        return cb_internal_request(host, CB_STEREO_CONFIG_REQ, payload, sizeof(payload), id);
    }

    if ((mask & (CB_DISPARITY_CFG_MODE | CB_DISPARITY_CFG_FOCAL)) !=
        (CB_DISPARITY_CFG_MODE | CB_DISPARITY_CFG_FOCAL))
        return -ENOTSUP;
    if (mask == (CB_DISPARITY_CFG_MODE | CB_DISPARITY_CFG_FOCAL))
        return cb_set_disparity_config(host, config->mode_id, config->focal_px, id);
    if ((mask & (CB_DISPARITY_CFG_PROJECTION | CB_DISPARITY_CFG_VERTICAL_FOV)) !=
        (CB_DISPARITY_CFG_PROJECTION | CB_DISPARITY_CFG_VERTICAL_FOV))
        return -ENOTSUP;
    if (mask & CB_DISPARITY_CFG_CX)
    {
        uint8_t payload[24];
        const float cy = (mask & CB_DISPARITY_CFG_CY) ? config->cy : NAN;
        write_u32_le(payload + 0, config->mode_id);
        write_float_le(payload + 4, config->focal_px);
        write_u32_le(payload + 8, config->projection);
        write_float_le(payload + 12, config->vertical_fov_deg);
        write_float_le(payload + 16, cy);
        write_float_le(payload + 20, config->cx);
        return cb_internal_request(host, CB_STEREO_CONFIG_REQ, payload, sizeof(payload), id);
    }
    if (mask & CB_DISPARITY_CFG_CY)
        return cb_set_disparity_config_with_cy(host, config->mode_id, config->focal_px,
                                               config->projection, config->vertical_fov_deg,
                                               config->cy, id);
    return cb_set_disparity_config_ex(host, config->mode_id, config->focal_px, config->projection,
                                      config->vertical_fov_deg, id);
}
static void decode_stereo_mode(const uint8_t *m, uint32_t version, cb_stereo_mode *d)
{
    d->id = read_u32_le(m);
    d->width = read_u32_le(m + 4);
    d->height = read_u32_le(m + 8);
    d->network_width = read_u32_le(m + 12);
    d->network_height = read_u32_le(m + 16);
    d->max_fps = version >= 2 ? read_u32_le(m + 20) : 0;
    d->projection = version >= 3 ? read_u32_le(m + 24) : 0;
    d->model_type = version >= 6 ? read_u32_le(m + 28) : 0;
}
static int stereo_status_layout(const uint8_t *p, size_t n, uint32_t *out_version,
                                uint32_t *out_header, uint32_t *out_stride)
{
    uint32_t version, header, stride;
    if (!p || n < 25)
        return -EINVAL;
    version = read_u32_le(p);
    if (version == 0)
        return -EINVAL;
    if (version <= 8)
    {
        stride = version >= 6 ? 32u : version >= 3 ? 28u : version == 2 ? 24u : 20u;
        header = version >= 8 ? 76u
                 : version >= 7 ? 44u
                 : version >= 5 ? 40u
                 : version == 4 ? 36u
                 : version == 3 ? 32u
                                : 24u;
    }
    else
    {
        if (n < 85)
            return -EINVAL;
        header = read_u32_le(p + 76);
        stride = read_u32_le(p + 80);
        if (header < 84u || stride < 32u || header >= n)
            return -EINVAL;
    }
    *out_version = version;
    *out_header = header;
    *out_stride = stride;
    return 0;
}

int cb_decode_stereo_status(const uint8_t *p, size_t n, cb_stereo_status *out)
{
    uint32_t count, version, stride, header;
    size_t message_offset, message_len;
    if (!p || !out || stereo_status_layout(p, n, &version, &header, &stride) != 0)
        return -EINVAL;
    count = read_u32_le(p + 20);
    if (n <= header || count > (n - header - 1) / stride)
        return -EINVAL;
    message_offset = header + (size_t)count * stride;
    if (version <= 8)
    {
        if (n - message_offset > sizeof(out->message) || p[n - 1] != 0)
            return -EINVAL;
        message_len = n - message_offset;
    }
    else
    {
        const uint8_t *nul = (const uint8_t *)memchr(p + message_offset, 0, n - message_offset);
        if (!nul)
            return -EINVAL;
        message_len = (size_t)(nul - (p + message_offset)) + 1u;
        if (message_len > sizeof(out->message))
            message_len = sizeof(out->message);
    }
    memset(out, 0, sizeof(*out));
    out->flags = read_u32_le(p + 4);
    out->error = (int32_t)read_u32_le(p + 8);
    out->mode_id = read_u32_le(p + 12);
    out->focal_px = read_float_le(p + 16);
    out->mode_count = count;
    out->projection = version >= 3 ? read_u32_le(p + 24) : 0;
    out->vertical_fov_deg = version >= 3 ? read_float_le(p + 28) : 180;
    out->cy = version >= 4 ? read_float_le(p + 32) : 0;
    out->maximum_disparity = version >= 5 ? read_float_le(p + 36) : 0;
    out->cx = version >= 7 ? read_float_le(p + 40) : 0;
    if (version >= 8)
        for (uint32_t i = 0; i < 2; ++i)
        {
            const uint8_t *v = p + 44 + 16 * i;
            cb_stereo_view_settings *s = &out->saved_views[i];
            s->mode_id = read_u32_le(v);
            s->focal_px = read_float_le(v + 4);
            s->principal = read_float_le(v + 8);
            s->vertical_fov_deg = read_float_le(v + 12);
            if (!isfinite(s->focal_px) || (s->mode_id && s->focal_px <= 0) ||
                !isfinite(s->principal) || !isfinite(s->vertical_fov_deg) ||
                s->vertical_fov_deg <= 0)
                return -EINVAL;
        }
    if (!isfinite(out->focal_px) || out->focal_px <= 0 || out->projection > 1 ||
        !isfinite(out->vertical_fov_deg) || out->vertical_fov_deg <= 0 || !isfinite(out->cy) ||
        !isfinite(out->maximum_disparity) || out->maximum_disparity < 0 || !isfinite(out->cx))
        return -EINVAL;
    for (uint32_t i = 0; i < count; ++i)
    {
        cb_stereo_mode d;
        decode_stereo_mode(p + header + (size_t)i * stride, version, &d);
        if (!d.id || !d.width || !d.height || !d.network_width || !d.network_height ||
            d.projection > 1 || (version >= 2 && !d.max_fps))
            return -EINVAL;
        if (d.id == out->mode_id)
        {
            if (version < 4)
                out->cy = (d.height - 1) * .5f;
            if (version < 7)
                out->cx = (d.width - 1) * .5f;
        }
    }
    memcpy(out->message, p + message_offset, message_len);
    out->message[sizeof(out->message) - 1] = '\0';
    return 0;
}
int cb_decode_stereo_modes(const uint8_t *p, size_t n, cb_stereo_mode *modes, size_t *count)
{
    cb_stereo_status status;
    uint32_t version, stride, header;
    int result;
    if (!count)
        return -EINVAL;
    result = cb_decode_stereo_status(p, n, &status);
    if (result)
        return result;
    if ((!modes && status.mode_count) || *count < status.mode_count)
    {
        *count = status.mode_count;
        return -ENOSPC;
    }
    if (stereo_status_layout(p, n, &version, &header, &stride) != 0)
        return -EINVAL;
    for (uint32_t i = 0; i < status.mode_count; ++i)
        decode_stereo_mode(p + header + (size_t)i * stride, version, modes + i);
    *count = status.mode_count;
    return 0;
}
float cb_fp16_to_float(uint16_t half)
{
    uint32_t sign = (uint32_t)(half & 0x8000u) << 16;
    uint32_t exponent = (half >> 10) & 31u, fraction = half & 1023u, bits;
    if (exponent == 0)
    {
        bits = sign;
        if (fraction)
        {
            int e = -14;
            while (!(fraction & 1024u))
            {
                fraction <<= 1;
                --e;
            }
            bits |= (uint32_t)(e + 127) << 23;
            bits |= (fraction & 1023u) << 13;
        }
    }
    else if (exponent == 31)
    {
        bits = sign | 0x7f800000u | (fraction << 13);
    }
    else
    {
        bits = sign | ((exponent + 112u) << 23) | (fraction << 13);
    }
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
int cb_decode_rectified_stereo(const uint8_t *p, size_t n, cb_rectified_stereo *out,
                               const uint8_t **left, const uint8_t **right)
{
    if (!p || !out || n < CB_RECTIFIED_HEADER_BYTES || n > 16u * 1024u * 1024u ||
        read_u32_le(p) != 1 || read_u32_le(p + 68) != CB_RECTIFIED_HEADER_BYTES)
        return -EINVAL;
    cb_rectified_stereo f = {0};
    f.generation = read_u32_le(p + 4);
    f.frame_id = read_u64_le(p + 8);
    f.timestamp_monotonic_ns = read_u64_le(p + 16);
    f.format = read_u32_le(p + 24);
    f.width = read_u32_le(p + 28);
    f.height = read_u32_le(p + 32);
    f.fx = read_float_le(p + 36);
    f.cx = read_float_le(p + 40);
    f.cy = read_float_le(p + 44);
    f.baseline_m = read_float_le(p + 48);
    f.projection = read_u32_le(p + 52);
    f.fy = read_float_le(p + 56);
    f.vertical_fov = read_float_le(p + 60);
    f.eye_bytes = read_u32_le(p + 64);
    if (!f.frame_id || !f.timestamp_monotonic_ns || !f.width || !f.height ||
        f.width > 32768 || f.height > 32768 ||
        (f.format != CB_RECTIFIED_GRAY8 && f.format != CB_RECTIFIED_RGB24) ||
        (uint64_t)f.width * f.height * f.format != f.eye_bytes ||
        CB_RECTIFIED_HEADER_BYTES + 2ull * f.eye_bytes != n ||
        f.projection > 1 || !isfinite(f.vertical_fov) ||
        !isfinite(f.fx) || !isfinite(f.fy) || !isfinite(f.cx) || !isfinite(f.cy) ||
        !isfinite(f.baseline_m) || f.fx <= 0 || f.fy <= 0 || f.baseline_m <= 0)
        return -EINVAL;
    f.stride = f.width * f.format;
    for (unsigned eye = 0; eye < 2; ++eye)
    {
        double *matrix = eye ? f.body_from_right : f.body_from_left;
        for (unsigned i = 0; i < 16; ++i)
        {
            uint64_t bits = read_u64_le(p + 72 + 128 * eye + 8 * i);
            memcpy(matrix + i, &bits, 8);
            if (!isfinite(matrix[i])) return -EINVAL;
        }
        if (matrix[12] || matrix[13] || matrix[14] || matrix[15] != 1.0) return -EINVAL;
    }
    *out = f;
    if (left) *left = p + CB_RECTIFIED_HEADER_BYTES;
    if (right) *right = p + CB_RECTIFIED_HEADER_BYTES + f.eye_bytes;
    return 0;
}

int cb_decode_disparity(const uint8_t *p, size_t n, cb_disparity *out, const uint8_t **disparity,
                        const uint8_t **rgb)
{
    size_t pixels;
    uint32_t version, header;
    if (!p || !out || n < 64)
        return -EINVAL;
    version = read_u32_le(p);
    if (version < 2)
        return -EINVAL;
    if (version == 2)
    {
        header = 64u;
    }
    else
    {
        if (n < 80)
            return -EINVAL;
        header = read_u32_le(p + 76);
        if (version == 3 && header != 80u)
            return -EINVAL;
        if (header < 80u || header > n)
            return -EINVAL;
    }
    if (n < header)
        return -EINVAL;
    memset(out, 0, sizeof(*out));
    out->generation = read_u32_le(p + 4);
    out->frame_id = read_u64_le(p + 8);
    out->timestamp_monotonic_ns = read_u64_le(p + 16);
    out->mode_id = read_u32_le(p + 24);
    out->width = read_u32_le(p + 28);
    out->height = read_u32_le(p + 32);
    out->focal_px = read_float_le(p + 36);
    out->cx = read_float_le(p + 40);
    out->cy = read_float_le(p + 44);
    out->baseline_metres = read_float_le(p + 48);
    out->disparity_format = read_u32_le(p + 52);
    if (!out->frame_id || !out->width || !out->height || out->disparity_format != CB_DISPARITY_FP16 ||
        !isfinite(out->focal_px) || out->focal_px <= 0 || !isfinite(out->cx) ||
        !isfinite(out->cy) || !isfinite(out->baseline_metres) || out->baseline_metres <= 0)
        return -EINVAL;
    out->projection = version >= 3 ? read_u32_le(p + 64) : 0;
    out->fy = version >= 3 ? read_float_le(p + 68) : out->focal_px;
    out->vertical_fov_deg = version >= 3 ? read_float_le(p + 72) : 0;
    if (out->projection > 1 || !isfinite(out->fy) || out->fy <= 0 ||
        !isfinite(out->vertical_fov_deg) || (out->projection == 1 && out->vertical_fov_deg <= 0))
        return -EINVAL;
    /* Bound multiplication by the actual payload before computing any sizes. */
    if (out->width > ((n - header) / 4) / out->height)
        return -EINVAL;
    pixels = (size_t)out->width * out->height;
    if (read_u32_le(p + 56) != pixels * 2 || read_u32_le(p + 60) != pixels * 2)
        return -EINVAL;
    if (version <= 3 ? (n != header + pixels * 4) : (n < header + pixels * 4))
        return -EINVAL;
    if (disparity)
        *disparity = p + header;
    if (rgb)
        *rgb = p + header + pixels * 2;
    return 0;
}

int cb_disparity_to_point(const cb_disparity *m, float u, float v, float d, float xyz[3])
{
    if (!m || !xyz || m->projection > 1 || !isfinite(u) || !isfinite(v) || !isfinite(d) || d <= 0 ||
        !isfinite(m->focal_px) || m->focal_px <= 0 || !isfinite(m->fy) || m->fy <= 0 ||
        !isfinite(m->cx) || !isfinite(m->cy) || !isfinite(m->baseline_metres) ||
        m->baseline_metres <= 0)
        return -EINVAL;
    const float r = m->focal_px * m->baseline_metres / d, b = (v - m->cy) / m->fy;
    xyz[0] = (u - m->cx) * r / m->focal_px;
    xyz[1] = m->projection == 1 ? r * sinf(b) : r * b;
    xyz[2] = m->projection == 1 ? r * cosf(b) : r;
    return isfinite(xyz[0]) && isfinite(xyz[1]) && isfinite(xyz[2]) && xyz[2] > 0 ? 0 : -EINVAL;
}
