// SPDX-License-Identifier: Apache-2.0
#include "cb_native_video.hpp"
#include "cb_h264_sei.hpp"

bool cb_parse_h264_metadata(const uint8_t *data, size_t bytes, CbVideoSession::Frame *frame)
{
    cb_h264::Metadata info{};
    if (!frame || !cb_h264::parse(data, bytes, info) ||
        (frame->width && frame->width != info.width) ||
        (frame->height && frame->height != info.height))
        return false;
    frame->sequence = info.sequence;
    frame->timestamp_ns = info.timestamp_ns;
    frame->width = info.width;
    frame->height = info.height;
    frame->flags = (info.timestamp_ns ? 1u : 0u) | (info.left_us ? 2u : 0u) | (info.right_us ? 4u : 0u);
    frame->exposure_us[0] = info.left_us;
    frame->exposure_us[1] = info.right_us;
    return true;
}
