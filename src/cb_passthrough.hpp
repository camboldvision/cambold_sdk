// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "cb_internal.h"
#include "cb_protocol.h"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>

// All calls use the existing control queue. The transport thread only
// delivers replies and never waits for consumers. There can be one unread
// block and one unacknowledged write, independently, per connection.
class CbPassthrough
{
    std::mutex mutex_;
    std::condition_variable cv_;
    uint64_t token_ = 0;
    bool open_ = false, writing_ = false, reading_ = false, credit_ = false;
    int ack_ = -1;
    uint8_t block_[CB_PASSTHROUGH_BLOCK];
    size_t pos_ = 0, end_ = 0;

    uint64_t reset()
    {
        const auto previous = token_;
        token_ = 0;
        open_ = writing_ = reading_ = credit_ = false;
        pos_ = end_ = 0;
        ack_ = -1;
        cv_.notify_all();
        return previous;
    }

  public:
    uint64_t disconnected()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return reset();
    }
    void reply(uint16_t type, uint64_t token, const uint8_t *p, size_t size)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!token || token != token_) return;
        if (type == CB_PASSTHROUGH_ACK && writing_ && ack_ < 0 && size == 4)
        {
            uint32_t count = uint32_t(p[0]) | uint32_t(p[1]) << 8 |
                             uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
            if (count > sizeof(block_)) { reset(); return; }
            ack_ = int(count);
        }
        else if (type == CB_PASSTHROUGH_DATA && credit_ && size && size <= sizeof(block_))
        {
            memcpy(block_, p, size);
            pos_ = 0;
            end_ = size;
            credit_ = false;
        }
        else
            reset();
        cv_.notify_all();
    }
    int close(cb_t *host)
    {
        const auto token = disconnected();
        return token ? cb_internal_request(host, CB_PASSTHROUGH_CLOSE, nullptr, 0, token) : 0;
    }
    int send(cb_t *host, const uint8_t *data, size_t bytes, uint32_t timeout, bool opening)
    {
        if (!timeout || (!opening && (!data || !bytes))) return -EINVAL;
        std::unique_lock<std::mutex> lock(mutex_);
        if (opening)
        {
            if (token_) return -EBUSY;
            if (!cb_connected(host)) return -ENOTCONN;
            if (!(cb_internal_capabilities(host) & CB_CAP_PASSTHROUGH)) return -ENOTSUP;
            token_ = cb_internal_next_request_id(host);
        }
        else if (!open_) return -ENOTCONN;
        if (writing_) return -EBUSY;
        const auto token = token_;
        const auto size = std::min(bytes, sizeof(block_));
        writing_ = true;
        ack_ = -1;
        const int rc = cb_internal_request(host, opening ? CB_PASSTHROUGH_OPEN : CB_PASSTHROUGH_WRITE,
                                           data, size, token);
        if (rc)
        {
            writing_ = false;
            if (opening) reset();
            return rc;
        }
        if (!cv_.wait_for(lock, std::chrono::milliseconds(timeout),
                          [&] { return token_ != token || ack_ >= 0; }))
        {
            reset();
            cb_internal_request(host, CB_PASSTHROUGH_CLOSE, nullptr, 0, token);
            return -ETIMEDOUT;
        }
        if (token_ != token) return opening ? -ECONNREFUSED : -ECONNRESET;
        writing_ = false;
        if (size_t(ack_) > size) { reset(); return -EIO; }
        if (opening) open_ = true;
        return !opening && !ack_ ? -EAGAIN : ack_;
    }
    int read(cb_t *host, uint8_t *out, size_t capacity, uint32_t timeout)
    {
        if (!out || !capacity) return -EINVAL;
        std::unique_lock<std::mutex> lock(mutex_);
        if (!open_) return -ENOTCONN;
        if (reading_) return -EBUSY;
        const auto token = token_;
        if (pos_ == end_ && !credit_)
        {
            int rc = cb_internal_request(host, CB_PASSTHROUGH_READ, nullptr, 0, token);
            if (rc) return rc;
            credit_ = true;
        }
        reading_ = true;
        // A timeout leaves the single outstanding read in flight.
        cv_.wait_for(lock, std::chrono::milliseconds(timeout),
                     [&] { return token_ != token || pos_ != end_; });
        if (token_ != token) return -ECONNRESET;
        reading_ = false;
        const auto count = std::min(capacity, end_ - pos_);
        memcpy(out, block_ + pos_, count);
        pos_ += count;
        return int(count);
    }
};
