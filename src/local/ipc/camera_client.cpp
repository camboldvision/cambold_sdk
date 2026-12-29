// SPDX-License-Identifier: Apache-2.0

#include "camera_client.h"

#include "camera_ipc.hpp"

#include <cerrno>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <vector>

struct camera_client
{
    CameraIpcConnection connection;
    CameraIpcRings rings;
    std::array<uint64_t, 2> rgb_cursor{};
    uint64_t imu_cursor = 0;
    uint64_t h264_cursor = 0;
    std::array<std::vector<uint8_t>, 2> rgb_buffers;
    std::vector<uint8_t> h264_buffer;
    std::vector<uint8_t> imu_buffer;
    CameraIpcRecord record{};
};

extern "C" camera_client_t *camera_client_open(const char *socket_path, uint32_t role,
                                               uint32_t stream_mask)
{
    if (!socket_path)
        return nullptr;
    auto *client = new camera_client;
    const int ret =
        client->connection.connect(socket_path, role, stream_mask, &client->rings, nullptr);
    if (ret)
    {
        delete client;
        return nullptr;
    }
    for (auto &buffer : client->rgb_buffers)
        buffer.resize(client->rings.payload_capacity(CAMERA_BROKER_RING_LEFT_RGB));
    client->imu_buffer.resize(sizeof(camera_broker_imu_sample));
    client->h264_buffer.resize(client->rings.payload_capacity(CAMERA_BROKER_RING_STEREO_H264));
    return client;
}

extern "C" void camera_client_close(camera_client_t *client)
{
    delete client;
}

extern "C" int camera_client_wait(camera_client_t *client, int timeout_ms)
{
    if (!client)
        return -EINVAL;
    pollfd pfd{client->rings.notification_fd(), POLLIN, 0};
    for (;;)
    {
        const int ret = poll(&pfd, 1, timeout_ms);
        if (ret < 0 && errno == EINTR)
            continue;
        if (ret < 0)
            return -errno;
        if (ret == 0)
            return 0;
        uint64_t value;
        while (read(pfd.fd, &value, sizeof(value)) == sizeof(value))
        {
        }
        return 1;
    }
}

extern "C" int camera_client_read_latest_image(camera_client_t *client, int camera_index,
                                             struct camera_client_frame *frame)
{
    if (!client || !frame || camera_index < 0 || camera_index > 1)
        return -EINVAL;
    const uint32_t ring_id =
        camera_index == 0 ? CAMERA_BROKER_RING_LEFT_RGB : CAMERA_BROKER_RING_RIGHT_RGB;
    if (!client->rings.read_latest(ring_id, &client->rgb_cursor[camera_index],
                                   client->rgb_buffers[camera_index].data(),
                                   client->rgb_buffers[camera_index].size(), &client->record))
        return -EAGAIN;
    frame->data = client->rgb_buffers[camera_index].data();
    frame->bytes = client->record.payload_size;
    frame->width = client->record.width;
    frame->height = client->record.height;
    frame->stride = client->record.stride;
    frame->format = client->record.format;
    frame->sequence = client->record.sequence;
    frame->timestamp_monotonic_ns = client->record.timestamp_monotonic_ns;
    frame->flags = client->record.flags;
    return 0;
}

extern "C" int camera_client_read_latest_rgb(camera_client_t *client, int camera_index,
                                             struct camera_client_frame *frame)
{
    const int result = camera_client_read_latest_image(client, camera_index, frame);
    if (result)
        return result;
    return frame->format == CAMERA_BROKER_FORMAT_RGB24 ? 0 : -EAGAIN;
}

extern "C" int camera_client_read_next_imu(camera_client_t *client,
                                           struct camera_client_imu *sample)
{
    if (!client || !sample)
        return -EINVAL;
    if (!client->rings.read_next(CAMERA_BROKER_RING_IMU, &client->imu_cursor,
                                 client->imu_buffer.data(), client->imu_buffer.size(),
                                 &client->record))
        return -EAGAIN;
    if (client->record.payload_size != sizeof(camera_broker_imu_sample))
        return -EPROTO;
    camera_broker_imu_sample raw{};
    std::memcpy(&raw, client->imu_buffer.data(), sizeof(raw));
    sample->sequence = raw.sequence;
    sample->timestamp_monotonic_ns = raw.timestamp_monotonic_ns;
    std::memcpy(sample->accel, raw.accel, sizeof(sample->accel));
    std::memcpy(sample->gyro, raw.gyro, sizeof(sample->gyro));
    sample->temperature = raw.temperature;
    sample->flags = raw.flags;
    return 0;
}

extern "C" int camera_client_read_latest_h264(camera_client_t *client,
                                              struct camera_client_frame *frame)
{
    if (!client || !frame)
        return -EINVAL;
    if (!client->rings.read_latest(CAMERA_BROKER_RING_STEREO_H264, &client->h264_cursor,
                                   client->h264_buffer.data(), client->h264_buffer.size(),
                                   &client->record))
        return -EAGAIN;
    if (client->record.format != CAMERA_BROKER_FORMAT_H264)
        return -EPROTO;
    frame->data = client->h264_buffer.data();
    frame->bytes = client->record.payload_size;
    frame->width = client->record.width;
    frame->height = client->record.height;
    frame->stride = client->record.stride;
    frame->format = client->record.format;
    frame->sequence = client->record.sequence;
    frame->timestamp_monotonic_ns = client->record.timestamp_monotonic_ns;
    frame->flags = client->record.flags;
    return 0;
}

static int send_subscription(camera_client_t *client, uint16_t type, uint32_t mask)
{
    if (!client || client->connection.fd() < 0)
        return -EINVAL;
    camera_broker_message message{};
    message.magic = CAMERA_BROKER_MAGIC;
    message.version = CAMERA_BROKER_VERSION;
    message.type = type;
    message.size = sizeof(message);
    message.stream_mask = mask;
    if (send(client->connection.fd(), &message, sizeof(message), MSG_NOSIGNAL) !=
        static_cast<ssize_t>(sizeof(message)))
        return -errno;
    return 0;
}

extern "C" int camera_client_subscribe(camera_client_t *client, uint32_t stream_mask)
{
    return send_subscription(client, CAMERA_BROKER_SUBSCRIBE, stream_mask);
}

extern "C" int camera_client_unsubscribe(camera_client_t *client, uint32_t stream_mask)
{
    return send_subscription(client, CAMERA_BROKER_UNSUBSCRIBE, stream_mask);
}

extern "C" int camera_client_fd(const camera_client_t *client)
{
    return client ? client->connection.fd() : -EINVAL;
}
