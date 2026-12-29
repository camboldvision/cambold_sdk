/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <cstddef>

class CbVideoSession
{
  public:
    struct Options
    {
        std::string device_id;
        uint32_t preferred_width = 0;
        uint32_t preferred_height = 0;
        uint16_t vendor_id = 0;
        uint16_t product_id = 0;
        bool allow_mjpeg = false;
    };

    struct Frame
    {
        // The capture backend owns this buffer until the synchronous callback returns.
        const uint8_t *h264 = nullptr;
        size_t h264_size = 0;
        const uint8_t *jpeg = nullptr;
        size_t jpeg_size = 0;
        uint64_t sequence = 0;
        uint64_t timestamp_ns = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t flags = 0;
        uint32_t exposure_us[2] = {0, 0};
    };

    using FrameCallback = std::function<void(const Frame &)>;

    explicit CbVideoSession(FrameCallback callback);
    CbVideoSession(FrameCallback callback, const Options &options);
    ~CbVideoSession();

    CbVideoSession(const CbVideoSession &) = delete;
    CbVideoSession &operator=(const CbVideoSession &) = delete;

    bool start(std::string *error);
    void stop();
    bool running() const;

  private:
    struct Impl;
    Impl *impl_ = nullptr;
};

bool cb_parse_h264_metadata(const uint8_t *, size_t, CbVideoSession::Frame *);
bool cb_parse_jpeg_metadata(const uint8_t *, size_t, CbVideoSession::Frame *);
