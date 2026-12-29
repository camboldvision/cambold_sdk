/* SPDX-License-Identifier: Apache-2.0 */
#include "cb_internal.h"
#include "cb_protocol.h"
#include "cb_passthrough.hpp"

#include "cb_disparity_assembler.hpp"
#include "cb_slam.hpp"
#include "cb_transport.hpp"
#include <nlohmann/json.hpp>
#include <cstdlib>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

struct cb
{
    void *impl;
};

namespace
{

using Clock = std::chrono::steady_clock;

constexpr size_t kControlQueueLimit = 128;
constexpr size_t kDebugTxLimit = 1024 * 1024;
constexpr size_t kDebugBurst = 512 * 1024;
constexpr size_t kDebugRxLimit = 256 * 1024;

template <class F> int api_result(F &&operation)
{
    try
    {
        return operation();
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

uint16_t get16(const uint8_t *p)
{
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8);
}

uint32_t get32(const uint8_t *p)
{
    uint32_t value = 0;
    for (unsigned int i = 0; i < 4; ++i)
        value |= (uint32_t)p[i] << (8u * i);
    return value;
}

void put16(std::vector<uint8_t> &out, uint16_t value)
{
    out.push_back((uint8_t)(value & 0xffu));
    out.push_back((uint8_t)((value >> 8) & 0xffu));
}

void put32(std::vector<uint8_t> &out, uint32_t value)
{
    for (unsigned int i = 0; i < 4; ++i)
        out.push_back((uint8_t)((value >> (8u * i)) & 0xffu));
}

void put64(std::vector<uint8_t> &out, uint64_t value)
{
    for (unsigned int i = 0; i < 8; ++i)
        out.push_back((uint8_t)((value >> (8u * i)) & 0xffu));
}

uint64_t monotonic_ns()
{
    const auto now = Clock::now().time_since_epoch();
    return (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

uint64_t initial_request_id()
{
    // A gadget may retain replies after a host closes its bulk handle. Do not
    // reuse another SDK instance's IDs and mistake those replies for new ones.
    // Keep the initial value exactly representable by JavaScript clients.
    static std::atomic<uint64_t> next{[] {
        uint64_t seed = monotonic_ns();
        try
        {
            std::random_device random;
            seed ^= (uint64_t(random()) << 32) ^ uint64_t(random());
        }
        catch (...)
        {
            seed ^= uint64_t(std::chrono::system_clock::now().time_since_epoch().count());
        }
        return (seed & ((uint64_t{1} << 52) - 1)) + 1;
    }()};
    return next.fetch_add(uint64_t{1} << 24);
}

void copy_string(const std::string &value, char *out, size_t capacity)
{
    if (!out || capacity == 0)
        return;
    const size_t count = std::min(value.size(), capacity - 1);
    std::memcpy(out, value.data(), count);
    out[count] = '\0';
}

class SdkImpl
{
  public:
    explicit SdkImpl(const cb_config &config)
        : callback_(config.callback), user_(config.user),
          control_baud_(config.control_baudrate ? config.control_baudrate : 115200)
    {
        if (config.control_port)
            control_requested_port_ = config.control_port;
    }

    explicit SdkImpl(const cb_open_options &options)
        : callback_(options.callback), user_(options.user),
          control_baud_(options.control_baudrate ? options.control_baudrate : 115200),
          vendor_id_(options.vendor_id), product_id_(options.product_id)
    {
        if (options.control_port)
            control_requested_port_ = options.control_port;
        if (options.device_id)
            requested_device_id_ = options.device_id;
    }

    ~SdkImpl()
    {
        close();
    }

    int open()
    {
        stopping_.store(false);
        slam_ = std::make_unique<CbSlam>([this](uint16_t type, const uint8_t *p, size_t n)
                                         { return send(type, p, n, next_request_id()); }, [this]
                                         { return connected_.load() && slam_supported_.load(); });
        disparity_thread_ = std::thread(&SdkImpl::disparity_main, this);
        control_thread_ = std::thread(&SdkImpl::control_thread_main, this);
        return 0;
    }

    void close()
    {
        if (slam_)
            slam_->stop();
        if (stopping_.exchange(true))
            return;
        control_cv_.notify_all();
        disparity_cv_.notify_all();
        debug_cv_.notify_all();
        debug_rx_cv_.notify_all();
        if (control_thread_.joinable())
            control_thread_.join();
        if (disparity_thread_.joinable())
            disparity_thread_.join();
        close_debug();
        {
            std::lock_guard<std::mutex> lock(control_tx_mutex_);
            control_tx_.clear();
        }
    }

    CbPassthrough passthrough;
    bool on_control_thread() const { return std::this_thread::get_id() == control_thread_.get_id(); }

    int get_rectified(uint64_t after, cb_rectified_stereo *info, uint8_t *left, size_t lc,
                      uint8_t *right, size_t rc)
    {
        if (!info) return -EINVAL;
        std::shared_ptr<std::vector<uint8_t>> frame;
        {
            std::lock_guard<std::mutex> lock(disparity_mutex_);
            frame = latest_rectified_;
        }
        if (!frame || get64(frame->data() + 8) <= after) return -EAGAIN;
        const uint8_t *l, *r;
        const int result = cb_decode_rectified_stereo(frame->data(), frame->size(), info, &l, &r);
        if (result) return result;
        const size_t bytes = info->eye_bytes;
        if (!left || !right || lc < bytes || rc < bytes) return -ENOSPC;
        const auto a = reinterpret_cast<uintptr_t>(left), b = reinterpret_cast<uintptr_t>(right);
        if ((a > b ? a - b : b - a) < bytes) return -EINVAL;
        memcpy(left, l, bytes);
        memcpy(right, r, bytes);
        return 0;
    }

    int get_disparity(uint64_t after, cb_disparity *info, uint16_t *d, size_t dc, uint16_t *rgb,
                      size_t cc)
    {
        if (!info)
            return -EINVAL;
        std::shared_ptr<std::vector<uint8_t>> frame;
        {
            std::lock_guard<std::mutex> lock(disparity_mutex_);
            frame = latest_disparity_;
        }
        if (!frame)
            return -EAGAIN;
        const uint8_t *disp, *color;
        int result = cb_decode_disparity(frame->data(), frame->size(), info, &disp, &color);
        if (result)
            return result;
        if (info->frame_id <= after)
            return -EAGAIN;
        const size_t pixels = size_t(info->width) * info->height;
        if (!d || !rgb || dc < pixels || cc < pixels)
            return -ENOSPC;
        for (size_t i = 0; i < pixels; ++i)
        {
            d[i] = get16(disp + i * 2);
            rgb[i] = get16(color + i * 2);
        }
        return 0;
    }
    int connected() const
    {
        return connected_.load() ? 1 : 0;
    }
    CbSlam *slam(bool start = true)
    {
        if (start && slam_)
            std::call_once(slam_start_, [this] { slam_->start(); });
        return slam_.get();
    }

    int refresh_connection()
    {
        const int hello = enqueue_frame(CB_HELLO_REQ, nullptr, 0, next_request_id());
        const int caps = enqueue_frame(CB_GET_CAPS_REQ, nullptr, 0, next_request_id());
        return hello != 0 ? hello : caps;
    }

    uint64_t next_request_id()
    {
        return request_id_.fetch_add(1);
    }

    int send(uint16_t type, const uint8_t *payload, size_t payload_size, uint64_t request_id)
    {
        if (type == CB_CALIBRATION_COMMAND && (!connected_ || !calibration_supported_))
            return !connected_ ? -ENOTCONN : -ENOTSUP;
#ifdef CB_SDK_LOCAL
        if (type == CB_TERMINAL_SIZE_SET_REQ)
        {
            if (payload_size != 4)
                return -EINVAL;
            terminal_size_ = uint32_t(get16(payload)) | (uint32_t(get16(payload + 2)) << 16);
        }
#endif
        if (!connected() && type != CB_HELLO_REQ && type != CB_GET_CAPS_REQ)
            return -ENOTCONN;
        return enqueue_frame(type, payload, payload_size, request_id);
    }

    int debug_open(const char *port, uint32_t baud)
    {
        {
            std::lock_guard<std::mutex> lock(debug_config_mutex_);
            debug_requested_port_ = (port && *port) ? port : std::string();
            debug_baud_ = baud ? baud : 115200;
            debug_requested_ = true;
            debug_stopping_ = false;
        }
        if (!debug_thread_.joinable())
            debug_thread_ = std::thread(&SdkImpl::debug_thread_main, this);
        debug_cv_.notify_all();
        return 0;
    }

    void close_debug()
    {
        {
            std::lock_guard<std::mutex> lock(debug_config_mutex_);
            debug_stopping_ = true;
            debug_requested_ = false;
        }
        debug_cv_.notify_all();
        if (debug_thread_.joinable())
            debug_thread_.join();
        debug_rx_cv_.notify_all();
        {
            std::lock_guard<std::mutex> lock(debug_rx_mutex_);
            debug_rx_.clear();
        }
        {
            std::lock_guard<std::mutex> lock(debug_tx_mutex_);
            debug_tx_.clear();
            debug_tx_bytes_ = 0;
            debug_link_lost_ = false;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        debug_port_.clear();
    }

    int debug_write(const uint8_t *data, size_t size)
    {
        if (!data && size != 0)
            return -EINVAL;
        if (size == 0)
            return 0;
        if (!debug_requested_.load())
            return -ENODEV;
        std::lock_guard<std::mutex> lock(debug_tx_mutex_);
        if (debug_stopping_.load() || debug_link_lost_)
            return -ENODEV;
        if (size > kDebugTxLimit - std::min(kDebugTxLimit, debug_tx_bytes_))
            return -EAGAIN;
        // Queue complete writes. Copying and popping each byte separately kept the
        // USB worker from feeding the endpoint during binary transfers.
        if (!debug_tx_.empty() && debug_tx_.back().size() + size <= 64 * 1024)
            debug_tx_.back().insert(debug_tx_.back().end(), data, data + size);
        else
            debug_tx_.emplace_back(data, data + size);
        debug_tx_bytes_ += size;
        debug_cv_.notify_all();
        return 0;
    }

    int debug_read(uint8_t *data, size_t size, int timeout_ms)
    {
        if (!data && size != 0)
            return -EINVAL;
        if (size == 0)
            return 0;
        std::unique_lock<std::mutex> lock(debug_rx_mutex_);
        const auto ready = [this] { return !debug_rx_.empty() || debug_stopping_ || stopping_; };
        if (timeout_ms < 0)
            debug_rx_cv_.wait(lock, ready);
        else if (timeout_ms > 0)
            debug_rx_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), ready);
        const size_t count = std::min(size, debug_rx_.size());
        for (size_t i = 0; i < count; ++i)
        {
            data[i] = debug_rx_.front();
            debug_rx_.pop_front();
        }
        return (int)count;
    }

    int copy_metrics(char *out, size_t capacity) const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (metrics_.empty())
            return -ENOENT;
        if (!out || capacity == 0)
            return -EINVAL;
        if (metrics_.size() + 1 > capacity)
            return -ENOSPC;
        std::memcpy(out, metrics_.c_str(), metrics_.size() + 1);
        return (int)metrics_.size();
    }

    int copy_error(char *out, size_t capacity) const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!out || capacity == 0)
            return -EINVAL;
        copy_string(error_, out, capacity);
        return (int)std::strlen(out);
    }

    int copy_control_port(char *out, size_t capacity) const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!out || capacity == 0)
            return -EINVAL;
        if (control_port_.empty())
            return -ENOENT;
        if (control_port_.size() + 1 > capacity)
            return -ENOSPC;
        std::memcpy(out, control_port_.c_str(), control_port_.size() + 1);
        return (int)control_port_.size();
    }

    int copy_debug_port(char *out, size_t capacity) const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!out || capacity == 0)
            return -EINVAL;
        if (debug_port_.empty())
            return -ENOENT;
        if (debug_port_.size() + 1 > capacity)
            return -ENOSPC;
        std::memcpy(out, debug_port_.c_str(), debug_port_.size() + 1);
        return (int)debug_port_.size();
    }

    int copy_device_name(char *out, size_t capacity) const
    {
        if (!out || capacity == 0)
            return -EINVAL;
        out[0] = '\0';
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (device_name_.empty())
            return -ENOENT;
        if (device_name_.size() + 1 > capacity)
            return -ENOSPC;
        std::memcpy(out, device_name_.c_str(), device_name_.size() + 1);
        return (int)device_name_.size();
    }

    int copy_device_id(char *out, size_t capacity) const
    {
        if (!out || capacity == 0)
            return -EINVAL;
        out[0] = '\0';
        std::lock_guard<std::mutex> lock(state_mutex_);
        const std::string &value =
            !active_device_id_.empty() ? active_device_id_ : requested_device_id_;
        if (value.empty())
            return -ENOENT;
        if (value.size() + 1 > capacity)
            return -ENOSPC;
        std::memcpy(out, value.c_str(), value.size() + 1);
        return (int)value.size();
    }

    int copy_device_serial(char *out, size_t capacity) const
    {
        if (!out || capacity == 0)
            return -EINVAL;
        out[0] = '\0';
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (device_serial_.empty())
            return -ENOENT;
        if (device_serial_.size() + 1 > capacity)
            return -ENOSPC;
        std::memcpy(out, device_serial_.c_str(), device_serial_.size() + 1);
        return (int)device_serial_.size();
    }

    uint32_t capabilities() const
    {
        return capabilities_.load(std::memory_order_acquire);
    }

    int get_device_info(cb_device_info *out_info) const
    {
        const size_t min_size = offsetof(cb_device_info, board_name) + 64u;
        if (!out_info || out_info->struct_size < min_size)
            return -EINVAL;
        const size_t caller_size = out_info->struct_size;
        cb_device_info full{};
        full.struct_size = static_cast<uint32_t>(std::min(caller_size, sizeof(cb_device_info)));
#ifdef CB_SDK_LOCAL
        full.backend = CB_BACKEND_LOCAL;
#else
        full.backend = CB_BACKEND_USB;
#endif
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            full.protocol_major = protocol_major_;
            full.protocol_minor = protocol_minor_;
            full.capabilities = capabilities_.load(std::memory_order_acquire);
            full.imu_odr_hz = imu_odr_hz_;
            full.video_width = video_width_;
            full.video_height = video_height_;
            full.default_fps = default_fps_;
            const std::string &id_value =
                !active_device_id_.empty() ? active_device_id_ : requested_device_id_;
            copy_string(id_value, full.device_id, sizeof(full.device_id));
            copy_string(device_serial_, full.serial, sizeof(full.serial));
            copy_string(device_name_, full.product_name, sizeof(full.product_name));
            copy_string(board_name_, full.board_name, sizeof(full.board_name));
            if (caller_size >= offsetof(cb_device_info, ota_version) + sizeof(full.ota_version))
                copy_string(ota_version_, full.ota_version, sizeof(full.ota_version));
        }
        std::memcpy(out_info, &full, full.struct_size);
        return 0;
    }

    int calibration_status(char *out, size_t capacity)
    {
        if (!out || !capacity)
            return -EINVAL;
        std::lock_guard<std::mutex> lock(calibration_mutex_);
        if (capacity <= calibration_status_.size())
            return -ENOSPC;
        std::memcpy(out, calibration_status_.c_str(), calibration_status_.size() + 1);
        return 0;
    }
    nlohmann::json calibration_capabilities()
    {
        std::lock_guard<std::mutex> lock(calibration_mutex_);
        return nlohmann::json::parse(calibration_status_);
    }

    int calibration_preview(uint64_t after, cb_calibration_preview *info, uint8_t *jpeg,
                            size_t *capacity)
    {
        if (!info || !capacity)
            return -EINVAL;
        std::shared_ptr<std::vector<uint8_t>> frame;
        {
            std::lock_guard<std::mutex> lock(disparity_mutex_);
            frame = latest_calibration_preview_;
        }
        if (!frame || get32(frame->data()) != 1 || get64(frame->data() + 16) <= after)
            return -EAGAIN;
        info->width = get32(frame->data() + 4);
        info->height = get32(frame->data() + 8);
        info->camera_count = get32(frame->data() + 12);
        info->sequence = get64(frame->data() + 16);
        info->timestamp_monotonic_ns = get64(frame->data() + 24);
        size_t size = frame->size() - 32, available = *capacity;
        *capacity = size;
        if (!jpeg || available < size)
            return -ENOSPC;
        std::memcpy(jpeg, frame->data() + 32, size);
        return 0;
    }

    int epipolar_preview(uint64_t after, cb_calibration_preview *info, char *json,
                         size_t *json_capacity, uint8_t *jpeg, size_t *jpeg_capacity)
    {
        if (!info || !json_capacity || !jpeg_capacity) return -EINVAL;
        std::shared_ptr<std::vector<uint8_t>> frame;
        {
            std::lock_guard<std::mutex> lock(disparity_mutex_);
            frame = latest_calibration_preview_;
        }
        if (!frame || get32(frame->data()) != 2 || get64(frame->data() + 16) <= after)
            return -EAGAIN;
        const size_t json_bytes = get32(frame->data() + 32), jpeg_bytes = get32(frame->data() + 36);
        const size_t json_available = *json_capacity, jpeg_available = *jpeg_capacity;
        *json_capacity = json_bytes + 1; *jpeg_capacity = jpeg_bytes;
        if (!json || !jpeg || json_available <= json_bytes || jpeg_available < jpeg_bytes)
            return -ENOSPC;
        info->width = get32(frame->data() + 4); info->height = get32(frame->data() + 8);
        info->camera_count = 2; info->sequence = get64(frame->data() + 16);
        info->timestamp_monotonic_ns = get64(frame->data() + 24);
        std::memcpy(json, frame->data() + 40, json_bytes); json[json_bytes] = 0;
        std::memcpy(jpeg, frame->data() + 40 + json_bytes, jpeg_bytes);
        return 0;
    }

  private:
    std::mutex calibration_mutex_;
    std::string calibration_status_ = "{}";
    std::shared_ptr<std::vector<uint8_t>> latest_calibration_preview_;
    std::vector<uint8_t> calibration_bytes_;
    uint64_t calibration_frame_id_ = 0;
    uint32_t calibration_total_ = 0;
    Clock::time_point calibration_start_{};
    std::vector<uint8_t> make_frame(uint16_t type, const uint8_t *payload, size_t payload_size,
                                    uint64_t request_id)
    {
        std::vector<uint8_t> frame;
        frame.reserve(CB_PROTOCOL_HEADER_SIZE + payload_size);
        put16(frame, CB_PROTOCOL_MAGIC);
        frame.push_back(CB_PROTOCOL_MAJOR);
        frame.push_back(CB_PROTOCOL_MINOR);
        put16(frame, CB_PROTOCOL_HEADER_SIZE);
        put16(frame, type);
        put32(frame, 0);
        put32(frame, (uint32_t)payload_size);
        put64(frame, request_id);
        put64(frame, sequence_.fetch_add(1));
        put64(frame, monotonic_ns());
        if (payload_size != 0 && payload != nullptr)
            frame.insert(frame.end(), payload, payload + payload_size);
        return frame;
    }

    int enqueue_frame(uint16_t type, const uint8_t *payload, size_t payload_size,
                      uint64_t request_id)
    {
        if (payload_size > CB_PROTOCOL_MAX_PAYLOAD)
            return -E2BIG;
        auto frame = make_frame(type, payload, payload_size, request_id);
        {
            std::lock_guard<std::mutex> lock(control_tx_mutex_);
#ifndef CB_SDK_LOCAL
            if (type == CB_IMU_STREAM_SET_REQ && payload_size && payload && payload[0] &&
                slam_ && slam_->imu_blocked())
                return -EBUSY;
#endif
            if (control_tx_.size() >= kControlQueueLimit)
                return -EAGAIN;
            control_tx_.push_back(std::move(frame));
        }
        control_cv_.notify_all();
        return 0;
    }

    void set_error(const std::string &error)
    {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            error_ = error;
        }
        emit(CB_EVENT_ERROR, 0, CB_RESULT_IO, nullptr, 0, error);
    }

    void emit(enum cb_event_type type, uint64_t request_id, int32_t result, const uint8_t *payload,
              size_t payload_size, const std::string &text = {})
    {
        if (!callback_)
            return;
        cb_event event{};
        event.type = type;
        event.request_id = request_id;
        event.result = result;
        event.payload = payload;
        event.payload_size = payload_size;
        event.text = text.empty() ? nullptr : text.c_str();
        callback_(&event, user_);
    }

    static uint64_t get64(const uint8_t *p)
    {
        uint64_t value = 0;
        for (unsigned int i = 0; i < 8; ++i)
            value |= (uint64_t)p[i] << (8u * i);
        return value;
    }

    void parse_control()
    {
        for (;;)
        {
            if (rx_.size() < CB_PROTOCOL_HEADER_SIZE)
                return;
            if (get16(rx_.data()) != CB_PROTOCOL_MAGIC || rx_[2] != CB_PROTOCOL_MAJOR ||
                get16(rx_.data() + 4) < CB_PROTOCOL_HEADER_SIZE || get16(rx_.data() + 4) > 256 ||
                get32(rx_.data() + 12) > CB_PROTOCOL_MAX_PAYLOAD)
            {
                rx_.erase(rx_.begin());
                continue;
            }
            const size_t header_size = get16(rx_.data() + 4);
            const size_t payload_size = get32(rx_.data() + 12);
            const size_t frame_size = header_size + payload_size;
            if (rx_.size() < frame_size)
                return;
            const uint16_t type = get16(rx_.data() + 6);
            const uint64_t request_id = get64(rx_.data() + 16);
            const uint8_t *payload = rx_.data() + header_size;
            handle_control(type, request_id, payload, payload_size);
            rx_.erase(rx_.begin(), rx_.begin() + frame_size);
        }
    }

    void disparity_main()
    {
        uint64_t last = 0, calibration_last = 0, rectified_last = 0;
        while (!stopping_)
        {
            std::shared_ptr<std::vector<uint8_t>> frame, calibration_frame, pair;
            {
                std::unique_lock<std::mutex> lock(disparity_mutex_);
                disparity_cv_.wait(lock,
                                   [&]
                                   {
                                       return stopping_ ||
                                              (latest_rectified_ && rectified_last != rectified_revision_) ||
                                              (latest_disparity_ &&
                                               get64(latest_disparity_->data() + 8) != last) ||
                                              (latest_calibration_preview_ &&
                                               get64(latest_calibration_preview_->data() + 16) !=
                                                   calibration_last);
                                   });
                if (stopping_)
                    break;
                if (latest_rectified_ && rectified_last != rectified_revision_)
                {
                    pair = latest_rectified_;
                    rectified_last = rectified_revision_;
                }
                if (latest_disparity_ && get64(latest_disparity_->data() + 8) != last)
                {
                    frame = latest_disparity_;
                    last = get64(frame->data() + 8);
                }
                if (latest_calibration_preview_ &&
                    get64(latest_calibration_preview_->data() + 16) != calibration_last)
                {
                    calibration_frame = latest_calibration_preview_;
                    calibration_last = get64(calibration_frame->data() + 16);
                }
            }
            if (frame)
                emit(CB_EVENT_DISPARITY, 0, 0, frame->data(), frame->size());
            if (pair)
                emit(CB_EVENT_RECTIFIED_STEREO, 0, 0, pair->data(), pair->size());
            if (calibration_frame)
                emit(get32(calibration_frame->data()) == 2 ? CB_EVENT_EPIPOLAR_PREVIEW : CB_EVENT_CALIBRATION_PREVIEW,
                     0, 0, calibration_frame->data(),
                     calibration_frame->size());
        }
    }
    void calibration_chunk(const uint8_t *p, size_t n)
    {
        if (n <= 24 || n > 4120)
        {
            calibration_bytes_.clear();
            return;
        }
        uint64_t id = get64(p);
        uint32_t total = get32(p + 12), offset = get32(p + 16);
        if (!id || total < 36 || total > 2 * 1024 * 1024 || offset > total || n - 24 > total - offset ||
            CbDisparityAssembler::crc32(p + 24, n - 24) != get32(p + 20))
        {
            calibration_bytes_.clear();
            return;
        }
        if (offset == 0)
        {
            calibration_bytes_.clear();
            calibration_frame_id_ = id;
            calibration_total_ = total;
            calibration_start_ = Clock::now();
        }
        if (id != calibration_frame_id_ || total != calibration_total_ ||
            offset != calibration_bytes_.size() ||
            Clock::now() - calibration_start_ > std::chrono::milliseconds(500))
        {
            calibration_bytes_.clear();
            return;
        }
        calibration_bytes_.insert(calibration_bytes_.end(), p + 24, p + n);
        if (calibration_bytes_.size() == total)
        {
            auto &v = calibration_bytes_;
            const auto version = get32(v.data());
            const bool valid_v1 = version == 1 && v[32] == 0xff && v[33] == 0xd8;
            const bool valid_v2 = version == 2 && v.size() >= 42 &&
                get32(v.data() + 32) <= 512 * 1024 && get32(v.data() + 36) >= 2 &&
                uint64_t(40) + get32(v.data() + 32) + get32(v.data() + 36) == v.size() &&
                v[40 + get32(v.data() + 32)] == 0xff && v[41 + get32(v.data() + 32)] == 0xd8;
            if ((valid_v1 || valid_v2) && get64(v.data() + 16) == id && get32(v.data() + 4) > 0 &&
                get32(v.data() + 8) > 0 && get32(v.data() + 12) == 2)
            {
                std::lock_guard<std::mutex> lock(disparity_mutex_);
                latest_calibration_preview_ = std::make_shared<std::vector<uint8_t>>(std::move(v));
                disparity_cv_.notify_one();
            }
            calibration_bytes_.clear();
        }
    }

    void handle_control(uint16_t type, uint64_t request_id, const uint8_t *payload, size_t size)
    {
        if (type == CB_PASSTHROUGH_DATA || type == CB_PASSTHROUGH_ACK || type == CB_PASSTHROUGH_CLOSE)
        {
            passthrough.reply(type, request_id, payload, size);
            return;
        }
        if (type == CB_CALIBRATION_STATUS)
        {
            std::string text(reinterpret_cast<const char *>(payload), size);
            const auto parsed = nlohmann::json::parse(text, nullptr, false);
            if (parsed.is_object() && parsed.contains("heartbeat_ns"))
            {
                std::lock_guard<std::mutex> lock(calibration_mutex_);
                calibration_status_ = text;
            }
            emit(CB_EVENT_CALIBRATION_STATUS, request_id, 0, payload, size, text);
            return;
        }
        if (type == CB_CALIBRATION_PREVIEW_CHUNK)
        {
            calibration_chunk(payload, size);
            return;
        }
        if (type == CB_SLAM_PACKET)
        {
            if (slam_)
                slam_->receive(payload, size);
            return;
        }
        if (type == CB_SLAM_LINK_STATUS)
        {
            if (slam_)
                slam_->link_status(payload, size);
            return;
        }
        if (type == CB_RECTIFIED_STEREO_RESET)
        {
            rectified_assembler_.reset();
            std::lock_guard<std::mutex> lock(disparity_mutex_);
            latest_rectified_.reset();
            return;
        }
        if (type == CB_RECTIFIED_STEREO_CHUNK)
        {
            if (auto frame = rectified_assembler_.accept(payload, size, true))
            {
                {
                    std::lock_guard<std::mutex> lock(disparity_mutex_);
                    latest_rectified_ = std::move(frame);
                    ++rectified_revision_;
                }
                disparity_cv_.notify_one();
            }
            return;
        }
        if (type == CB_DISPARITY_CHUNK)
        {
            auto frame = disparity_assembler_.accept(payload, size);
            if (frame)
            {
                cb_disparity info{};
                if (cb_decode_disparity(frame->data(), frame->size(), &info, nullptr, nullptr) == 0)
                {
                    {
                        std::lock_guard<std::mutex> lock(disparity_mutex_);
                        latest_disparity_ = std::move(frame);
                    }
                    disparity_cv_.notify_one();
                }
            }
            return;
        }
        if (type == CB_STEREO_STATUS_EVT)
        {
            cb_stereo_status status{};
            const int r = cb_decode_stereo_status(payload, size, &status);
            if (!r && !(status.flags & CB_STEREO_ENABLED))
            {
                disparity_assembler_.reset();
                std::lock_guard<std::mutex> lock(disparity_mutex_);
                latest_disparity_.reset();
            }
            emit(CB_EVENT_STEREO_STATUS, request_id, r, payload, size,
                 r ? "Invalid stereo status" : status.message);
            return;
        }
        if (type == CB_HELLO_RSP)
        {
            const uint32_t caps = size >= 8 ? get32(payload + 4) : 0u;
            capabilities_.store(caps, std::memory_order_release);
            slam_supported_ = (caps & CB_CAP_SLAM) != 0;
            calibration_supported_ = (caps & CB_CAP_CALIBRATION) != 0;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (size >= 4)
                {
                    protocol_major_ = static_cast<uint8_t>(get16(payload));
                    protocol_minor_ = static_cast<uint8_t>(get16(payload + 2));
                }
                if (size >= 24)
                {
                    imu_odr_hz_ = get32(payload + 8);
                    video_width_ = get32(payload + 12);
                    video_height_ = get32(payload + 16);
                    default_fps_ = get32(payload + 20);
                }
                ota_version_.clear();
                if (size > 24)
                {
                    size_t len = 0;
                    while (24 + len < size && payload[24 + len] != 0)
                        ++len;
                    board_name_.assign(reinterpret_cast<const char *>(payload + 24), len);
                    const size_t offset = 24 + len + 1;
                    if ((caps & CB_CAP_OTA_VERSION) && offset < size)
                    {
                        const auto *first = payload + offset;
                        const auto *last = std::find(first, payload + size, 0);
                        if (last != payload + size && last - first <= 48 &&
                            std::all_of(first, last, [](uint8_t c) {
                                return (c < 128 && std::isalnum(c)) || c == '.' || c == '_' ||
                                       c == '+' || c == '-';
                            }))
                            ota_version_.assign(reinterpret_cast<const char *>(first), last - first);
                    }
                }
            }
            if (!connected_.exchange(true))
            {
                emit(CB_EVENT_CONNECTED, request_id, 0, payload, size);
                (void)enqueue_frame(CB_STEREO_STATUS_REQ, nullptr, 0, next_request_id());
                (void)enqueue_frame(CB_DEVICE_CONFIG_REQ, nullptr, 0, next_request_id());
            }
            return;
        }
        if (type == CB_GET_CAPS_RSP)
        {
            if (size >= 4)
            {
                const uint32_t caps = get32(payload);
                capabilities_.store(caps, std::memory_order_release);
                slam_supported_ = (caps & CB_CAP_SLAM) != 0;
                calibration_supported_ = (caps & CB_CAP_CALIBRATION) != 0;
            }
            return;
        }
        if (type == CB_DEVICE_CONFIG_EVT)
        {
            cb_device_config config{};
            const int result = cb_decode_device_config(payload, size, &config);
            emit(CB_EVENT_DEVICE_CONFIG, request_id, result, payload, size);
            return;
        }
        if (type == CB_CONTROL_RESULT_EVT)
        {
            int32_t result = CB_RESULT_INVALID;
            if (size >= 12)
                result = (int32_t)get32(payload + 8);
            std::string text;
            if (size > 12)
                text.assign((const char *)payload + 12, size - 12);
            emit(CB_EVENT_RESULT, request_id, result, size > 12 ? payload + 12 : nullptr,
                 size > 12 ? size - 12 : 0, text);
            return;
        }
        if (type == CB_SYSTEM_METRICS_EVT || type == CB_STREAM_STATUS_EVT)
        {
            const std::string text((const char *)payload, size);
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (type == CB_SYSTEM_METRICS_EVT)
                    metrics_ = text;
                else
                    stream_status_ = text;
            }
            emit(type == CB_SYSTEM_METRICS_EVT ? CB_EVENT_METRICS : CB_EVENT_STREAM_STATUS,
                 request_id, 0, payload, size, text);
            return;
        }
        if (type == CB_SENSOR_STATUS)
        {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                stream_status_.assign((const char *)payload, size);
            }
            emit(CB_EVENT_SENSOR_STATUS, request_id, 0, payload, size,
                 std::string((const char *)payload, size));
            return;
        }
        if (type == CB_IMU_STREAM_STATUS_EVT)
        {
            cb_event event{};
            event.type = CB_EVENT_IMU_STATUS;
            event.request_id = request_id;
            event.enabled = size > 0 && payload[0] != 0;
            event.payload = payload;
            event.payload_size = size;
            if (callback_)
                callback_(&event, user_);
            return;
        }
        if (type == CB_IMU_BATCH || type == CB_FRAME_META)
        {
            emit(type == CB_IMU_BATCH ? CB_EVENT_IMU_BATCH : CB_EVENT_FRAME_META, request_id, 0,
                 payload, size);
        }
    }

    void mark_control_disconnected()
    {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            device_name_.clear();
            active_device_id_.clear();
            device_serial_.clear();
            board_name_.clear();
            ota_version_.clear();
            protocol_major_ = 0;
            protocol_minor_ = 0;
            imu_odr_hz_ = 0;
            video_width_ = 0;
            video_height_ = 0;
            default_fps_ = 0;
        }
        passthrough.disconnected();
        capabilities_.store(0, std::memory_order_release);
        slam_supported_ = false;
        calibration_supported_ = false;
        calibration_bytes_.clear();
        calibration_frame_id_ = 0;
        calibration_total_ = 0;
        {
            std::lock_guard<std::mutex> lock(calibration_mutex_);
            calibration_status_ = "{}";
        }
        if (slam_)
            slam_->disconnected();
        rectified_assembler_.reset();
        disparity_assembler_.reset();
        {
            std::lock_guard<std::mutex> lock(disparity_mutex_);
            latest_disparity_.reset();
            latest_rectified_.reset();
            latest_calibration_preview_.reset();
        }
        if (connected_.exchange(false))
            emit(CB_EVENT_DISCONNECTED, 0, CB_RESULT_IO, nullptr, 0);
    }

    bool open_control_port()
    {
        CbTransportOpenOptions open_options;
        open_options.control = true;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            open_options.requested_port = control_requested_port_;
            open_options.device_id = requested_device_id_;
            open_options.vendor_id = vendor_id_;
            open_options.product_id = product_id_;
        }
        std::string error;
        auto candidate = CbTransport::open(open_options, &error);
        if (!candidate)
        {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                control_port_.clear();
                device_name_.clear();
                active_device_id_.clear();
                device_serial_.clear();
            }
            if (!error.empty())
                set_error(error);
            return false;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            control_port_ = candidate->name();
            device_name_ = candidate->device_name();
            active_device_id_ = candidate->device_id();
            device_serial_ = candidate->device_serial();
        }
        try
        {
            control_ = std::move(candidate);
            (void)enqueue_frame(CB_HELLO_REQ, nullptr, 0, next_request_id());
            (void)enqueue_frame(CB_GET_CAPS_REQ, nullptr, 0, next_request_id());
            return true;
        }
        catch (const std::exception &e)
        {
            set_error(e.what());
            return false;
        }
    }

    void control_thread_main()
    {
        std::vector<uint8_t> chunk(64 * 1024);
        unsigned int reconnect_ms = 250;
        uint64_t wire_stream = 0;
        auto next_handshake = Clock::now();
        auto next_heartbeat = Clock::now();
        while (!stopping_.load())
        {
            if (!control_)
            {
                if (!open_control_port())
                {
                    std::unique_lock<std::mutex> lock(control_wait_mutex_);
                    control_cv_.wait_for(lock, std::chrono::milliseconds(reconnect_ms),
                                         [this] { return stopping_.load(); });
                    reconnect_ms = std::min(5000u, reconnect_ms * 2u);
                    continue;
                }
                reconnect_ms = 250;
                next_handshake = Clock::now();
            }

            try
            {
                bool did_work = false;
                if (connected_ && Clock::now() >= next_heartbeat)
                {
                    (void)enqueue_frame(CB_HEARTBEAT, nullptr, 0, next_request_id());
                    next_heartbeat = Clock::now() + std::chrono::seconds(2);
                }
                /* A USB gadget can enumerate before the board-side protocol
                 * worker opens ttyGS1.  Keep retrying the handshake on the
                 * already-open bulk interface instead of leaving the UI in waiting
                 * forever after the first HELLO was lost. */
                if (!connected_.load() && Clock::now() >= next_handshake)
                {
                    (void)enqueue_frame(CB_HELLO_REQ, nullptr, 0, next_request_id());
                    (void)enqueue_frame(CB_GET_CAPS_REQ, nullptr, 0, next_request_id());
                    next_handshake = Clock::now() + std::chrono::milliseconds(500);
                    did_work = true;
                }
                for (;;)
                {
                    std::vector<uint8_t> frame;
                    {
                        std::lock_guard<std::mutex> lock(control_tx_mutex_);
                        if (control_tx_.empty())
                            break;
                        frame = std::move(control_tx_.front());
                        control_tx_.pop_front();
                    }
                    const size_t written = control_->write(frame);
                    if (written != frame.size())
                        throw std::runtime_error("short control write");
                    // A queued close may still be pending when cb_close stops
                    // the queue. Track the stream the device actually saw.
                    const auto type = get16(frame.data() + 6);
                    if (type == CB_PASSTHROUGH_OPEN)
                        wire_stream = get64(frame.data() + 16);
                    else if (type == CB_PASSTHROUGH_CLOSE && wire_stream == get64(frame.data() + 16))
                        wire_stream = 0;
                    did_work = true;
                }
                /* The libusb bulk read has a short timeout, so this remains a
                   bounded, non-blocking poll while still submitting a real
                   bulk-IN transfer to the gadget. */
                const size_t count = control_->read(chunk.data(), chunk.size());
                if (count != 0)
                {
                    rx_.insert(rx_.end(), chunk.begin(), chunk.begin() + count);
                    parse_control();
                    did_work = true;
                }
                if (!did_work)
                {
                    std::unique_lock<std::mutex> lock(control_wait_mutex_);
                    control_cv_.wait_for(lock, std::chrono::milliseconds(2),
                                         [this] { return stopping_.load(); });
                }
            }
            catch (const std::exception &e)
            {
                set_error(e.what());
                try
                {
                    control_->close();
                }
                catch (...)
                {
                }
                control_.reset();
                rx_.clear();
                mark_control_disconnected();
                wire_stream = 0;
                {
                    std::lock_guard<std::mutex> guard(control_tx_mutex_);
                    control_tx_.erase(std::remove_if(control_tx_.begin(), control_tx_.end(),
                        [](const std::vector<uint8_t> &f) {
                            const auto type = get16(f.data() + 6);
                            return (type >= CB_PASSTHROUGH_OPEN && type <= CB_PASSTHROUGH_CLOSE);
                        }), control_tx_.end());
                }
                std::unique_lock<std::mutex> lock(control_wait_mutex_);
                control_cv_.wait_for(lock, std::chrono::milliseconds(reconnect_ms),
                                     [this] { return stopping_.load(); });
                reconnect_ms = std::min(5000u, reconnect_ms * 2u);
            }
        }
        if (control_)
        {
            if (connected_)
            {
                try
                {
                    passthrough.disconnected();
                    if (wire_stream)
                        control_->write(make_frame(CB_PASSTHROUGH_CLOSE, nullptr, 0, wire_stream));
                    const uint8_t off = 0;
                    for (const auto type :
                         {CB_IMU_STREAM_SET_REQ, CB_STEREO_ENABLE_REQ, CB_RECTIFIED_STEREO_REQ, CB_SLAM_LINK})
                    {
                        if (type == CB_RECTIFIED_STEREO_REQ && !(capabilities_.load() & CB_CAP_RECTIFIED_STEREO))
                            continue;
                        control_->write(make_frame(type, &off, 1, next_request_id()));
                    }
                }
                catch (...)
                {
                }
            }
            try
            {
                control_->close();
            }
            catch (...)
            {
            }
            control_.reset();
        }
        mark_control_disconnected();
    }

    void append_debug_rx(const uint8_t *data, size_t size)
    {
        std::lock_guard<std::mutex> lock(debug_rx_mutex_);
        if (size > kDebugRxLimit)
        {
            data += size - kDebugRxLimit;
            size = kDebugRxLimit;
        }
        while (debug_rx_.size() + size > kDebugRxLimit)
            debug_rx_.pop_front();
        debug_rx_.insert(debug_rx_.end(), data, data + size);
        debug_rx_cv_.notify_all();
    }

    void debug_thread_main()
    {
        std::vector<uint8_t> chunk(4096);
        unsigned int reconnect_ms = 250;
        while (true)
        {
            bool stopping;
            bool requested;
            std::string requested_port;
            uint32_t baud;
            {
                std::lock_guard<std::mutex> lock(debug_config_mutex_);
                stopping = debug_stopping_;
                requested = debug_requested_;
                requested_port = debug_requested_port_;
                baud = debug_baud_;
            }
            (void)baud; /* bulk endpoints have no baud-rate setting */
            if (stopping || !requested)
                break;
            if (!debug_)
            {
                CbTransportOpenOptions debug_options;
                debug_options.requested_port = requested_port;
                debug_options.control = false;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    debug_options.device_id =
                        !active_device_id_.empty() ? active_device_id_ : requested_device_id_;
                    debug_options.vendor_id = vendor_id_;
                    debug_options.product_id = product_id_;
                }
                std::string error;
                auto candidate = CbTransport::open(debug_options, &error);
                if (!candidate)
                {
                    if (!error.empty())
                        set_error(error);
                    std::unique_lock<std::mutex> lock(debug_tx_mutex_);
                    debug_cv_.wait_for(lock, std::chrono::milliseconds(reconnect_ms),
                                       [this] { return debug_stopping_.load(); });
                    reconnect_ms = std::min(5000u, reconnect_ms * 2u);
                    continue;
                }
                debug_ = std::move(candidate);
                {
                    std::lock_guard<std::mutex> lock(debug_tx_mutex_);
                    debug_link_lost_ = false;
                }
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    debug_port_ = debug_->name();
                }
                reconnect_ms = 250;
            }
            const uint32_t dimensions = terminal_size_.load();
            if (dimensions)
                (void)debug_->resize_terminal(uint16_t(dimensions), uint16_t(dimensions >> 16));
            try
            {
                // Poll IN regularly even while the producer keeps TX full.
                size_t sent = 0;
                while (sent < kDebugBurst && !debug_stopping_)
                {
                    std::vector<uint8_t> bytes;
                    {
                        std::lock_guard<std::mutex> lock(debug_tx_mutex_);
                        if (debug_tx_.empty())
                            break;
                        bytes.swap(debug_tx_.front());
                        debug_tx_.pop_front();
                        debug_tx_bytes_ -= bytes.size();
                    }
                    const size_t written = debug_->write(bytes);
                    if (written != bytes.size())
                        throw std::runtime_error("short debug write");
                    sent += written;
                }
                // Poll pending WinUSB reads without a timer tick between bursts.
                // libusb uses a bounded 1 ms poll even when passed zero.
                const size_t count = debug_->read(chunk.data(), chunk.size(), sent ? 0 : 1);
                if (count != 0)
                    append_debug_rx(chunk.data(), count);
                // Wait for the first reply immediately after sending a burst.
                if (count == 0 && sent == 0)
                {
                    std::unique_lock<std::mutex> lock(debug_tx_mutex_);
                    debug_cv_.wait_for(lock, std::chrono::milliseconds(5),
                                       [this] { return debug_stopping_.load() || !debug_tx_.empty(); });
                }
            }
            catch (const std::exception &e)
            {
                set_error(e.what());
                try
                {
                    debug_->close();
                }
                catch (...)
                {
                }
                debug_.reset();
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    debug_port_.clear();
                }
                // Never replay a partial binary stream into a new login session.
                {
                    std::lock_guard<std::mutex> lock(debug_tx_mutex_);
                    debug_link_lost_ = true;
                    debug_tx_.clear();
                    debug_tx_bytes_ = 0;
                }
                std::unique_lock<std::mutex> lock(debug_tx_mutex_);
                debug_cv_.wait_for(lock, std::chrono::milliseconds(reconnect_ms),
                                   [this] { return debug_stopping_.load(); });
                reconnect_ms = std::min(5000u, reconnect_ms * 2u);
            }
        }
        if (debug_)
        {
            try
            {
                debug_->close();
            }
            catch (...)
            {
            }
            debug_.reset();
        }
    }

    std::string control_port() const
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return control_port_;
    }

    cb_event_callback callback_ = nullptr;
    void *user_ = nullptr;
    uint32_t control_baud_ = 115200;
    uint16_t vendor_id_ = 0;
    uint16_t product_id_ = 0;
    std::string requested_device_id_;
    std::string active_device_id_;
    std::string device_serial_;
    std::string control_requested_port_;
    std::string control_port_;
    std::string debug_port_;
    std::string device_name_;
    std::string board_name_;
    std::string ota_version_;
    uint8_t protocol_major_ = 0;
    uint8_t protocol_minor_ = 0;
    uint32_t imu_odr_hz_ = 0;
    uint32_t video_width_ = 0;
    uint32_t video_height_ = 0;
    uint32_t default_fps_ = 0;
    std::atomic<uint32_t> capabilities_{0};
    std::atomic<uint32_t> terminal_size_{0};
    std::unique_ptr<CbTransport> control_;
    std::unique_ptr<CbTransport> debug_;

    mutable std::mutex state_mutex_;
    std::string metrics_;
    std::string stream_status_;
    std::string error_;

    std::atomic<bool> stopping_{false};
    std::atomic<bool> connected_{false};
    std::atomic<bool> slam_supported_{false};
    std::atomic<bool> calibration_supported_{false};
    std::unique_ptr<CbSlam> slam_;
    std::once_flag slam_start_;
    std::atomic<uint64_t> request_id_{initial_request_id()};
    std::atomic<uint64_t> sequence_{1};

    CbDisparityAssembler disparity_assembler_, rectified_assembler_;
    std::shared_ptr<std::vector<uint8_t>> latest_rectified_;
    uint64_t rectified_revision_ = 0;
    std::mutex disparity_mutex_;
    std::condition_variable disparity_cv_;
    std::shared_ptr<std::vector<uint8_t>> latest_disparity_;
    std::thread disparity_thread_;
    std::thread control_thread_;
    std::mutex control_tx_mutex_;
    std::deque<std::vector<uint8_t>> control_tx_;
    std::mutex control_wait_mutex_;
    std::condition_variable control_cv_;
    std::vector<uint8_t> rx_;

    std::thread debug_thread_;
    std::mutex debug_config_mutex_;
    std::string debug_requested_port_;
    uint32_t debug_baud_ = 115200;
    std::atomic<bool> debug_requested_{false};
    std::atomic<bool> debug_stopping_{true};
    std::mutex debug_tx_mutex_;
    std::deque<std::vector<uint8_t>> debug_tx_;
    size_t debug_tx_bytes_ = 0;
    bool debug_link_lost_ = false;
    std::mutex debug_rx_mutex_;
    std::condition_variable debug_rx_cv_;
    std::deque<uint8_t> debug_rx_;
    std::condition_variable debug_cv_;
};

SdkImpl *impl(cb_t *host)
{
    return host ? static_cast<SdkImpl *>(host->impl) : nullptr;
}

const SdkImpl *impl(const cb_t *host)
{
    return host ? static_cast<const SdkImpl *>(host->impl) : nullptr;
}

} // namespace

extern "C" int cb_internal_enumerate_devices(cb_device_desc *out_devices, size_t *inout_count)
{
    if (!inout_count)
        return -EINVAL;
    return api_result(
        [&]
        {
            const auto found = CbTransport::enumerate();
            if (!out_devices || *inout_count < found.size())
            {
                *inout_count = found.size();
                return found.empty() ? 0 : -ENOSPC;
            }
            const size_t caller_stride =
                (!found.empty() && out_devices[0].struct_size > 0)
                    ? std::min<size_t>(out_devices[0].struct_size, sizeof(cb_device_desc))
                    : sizeof(cb_device_desc);
            for (size_t i = 0; i < found.size(); ++i)
            {
                cb_device_desc item{};
                item.struct_size = static_cast<uint32_t>(caller_stride);
                item.backend = found[i].backend;
                item.vendor_id = found[i].vendor_id;
                item.product_id = found[i].product_id;
                item.bus_number = found[i].bus_number;
                item.device_address = found[i].device_address;
                item.flags = found[i].flags;
                copy_string(found[i].id, item.id, sizeof(item.id));
                copy_string(found[i].serial, item.serial, sizeof(item.serial));
                copy_string(found[i].product, item.product, sizeof(item.product));
                copy_string(found[i].location, item.location, sizeof(item.location));
                std::memcpy(&out_devices[i], &item, caller_stride);
            }
            *inout_count = found.size();
            return 0;
        });
}

extern "C" int cb_internal_open(const cb_config *config, cb_t **out_host)
{
    if (!out_host)
        return -EINVAL;
    *out_host = nullptr;
    if (!config)
        return -EINVAL;
    try
    {
        auto host = std::make_unique<cb>();
        auto object = std::make_unique<SdkImpl>(*config);
        const int result = object->open();
        if (result)
            return result;
        host->impl = object.release();
        *out_host = host.release();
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

extern "C" int cb_internal_open_ex(const cb_open_options *options, cb_t **out_host)
{
    const size_t min_size = offsetof(cb_open_options, user) + sizeof(void *);
    if (!out_host)
        return -EINVAL;
    *out_host = nullptr;
    if (!options || options->struct_size < min_size)
        return -EINVAL;
    try
    {
        auto host = std::make_unique<cb>();
        auto object = std::make_unique<SdkImpl>(*options);
        const int result = object->open();
        if (result)
            return result;
        host->impl = object.release();
        *out_host = host.release();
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

extern "C" void cb_internal_close(cb_t *host)
{
    if (!host)
        return;
    delete impl(host);
    delete host;
}

extern "C" int cb_internal_connected(const cb_t *host)
{
    const auto *object = impl(host);
    return object ? object->connected() : 0;
}

extern "C" int cb_internal_refresh_connection(cb_t *host)
{
    auto *object = impl(host);
    return api_result([&] { return object ? object->refresh_connection() : -EINVAL; });
}

extern "C" uint64_t cb_internal_next_request_id(cb_t *host)
{
    auto *object = impl(host);
    return object ? object->next_request_id() : 0;
}

extern "C" int cb_internal_request(cb_t *host, uint16_t type, const uint8_t *payload,
                                   size_t payload_size, uint64_t request_id)
{
    if (payload_size && !payload)
        return -EINVAL;
    auto *object = impl(host);
    try
    {
        return object ? object->send(type, payload, payload_size, request_id) : -EINVAL;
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

extern "C" int cb_internal_debug_open(cb_t *host, const char *port, uint32_t baudrate)
{
    auto *object = impl(host);
    return api_result([&] { return object ? object->debug_open(port, baudrate) : -EINVAL; });
}

extern "C" void cb_internal_debug_close(cb_t *host)
{
    if (auto *object = impl(host))
        object->close_debug();
}

extern "C" int cb_internal_debug_write(cb_t *host, const uint8_t *data, size_t size)
{
    auto *object = impl(host);
    return api_result([&] { return object ? object->debug_write(data, size) : -EINVAL; });
}

extern "C" int cb_internal_debug_read(cb_t *host, uint8_t *data, size_t size, int timeout_ms)
{
    auto *object = impl(host);
    return object ? object->debug_read(data, size, timeout_ms) : -EINVAL;
}

extern "C" int cb_internal_copy_control_port(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_control_port(out, capacity) : -EINVAL;
}

extern "C" int cb_internal_copy_debug_port(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_debug_port(out, capacity) : -EINVAL;
}

extern "C" int cb_internal_copy_device_name(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_device_name(out, capacity) : -EINVAL;
}

extern "C" int cb_internal_copy_device_id(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_device_id(out, capacity) : -EINVAL;
}

extern "C" int cb_internal_copy_device_serial(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_device_serial(out, capacity) : -EINVAL;
}

extern "C" int cb_internal_get_device_info(const cb_t *host, cb_device_info *out_info)
{
    const auto *object = impl(host);
    return object ? object->get_device_info(out_info) : -EINVAL;
}

extern "C" uint32_t cb_internal_capabilities(const cb_t *host)
{
    const auto *object = impl(host);
    return object ? object->capabilities() : 0u;
}

extern "C" int cb_internal_copy_metrics(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_metrics(out, capacity) : -EINVAL;
}

extern "C" int cb_internal_copy_error(const cb_t *host, char *out, size_t capacity)
{
    const auto *object = impl(host);
    return object ? object->copy_error(out, capacity) : -EINVAL;
}

extern "C" int cb_passthrough_open(cb_t *host, uint32_t timeout)
{
    auto *p = impl(host);
    if (!p) return -EINVAL;
    return p->on_control_thread() ? -EDEADLK : p->passthrough.send(host, nullptr, 0, timeout, true);
}
extern "C" int cb_passthrough_write(cb_t *host, const uint8_t *data, size_t size, uint32_t timeout)
{
    auto *p = impl(host);
    if (!p) return -EINVAL;
    return p->on_control_thread() ? -EDEADLK : p->passthrough.send(host, data, size, timeout, false);
}
extern "C" int cb_passthrough_read(cb_t *host, uint8_t *data, size_t size, uint32_t timeout)
{
    auto *p = impl(host);
    if (!p) return -EINVAL;
    return p->on_control_thread() ? -EDEADLK : p->passthrough.read(host, data, size, timeout);
}
extern "C" int cb_passthrough_close(cb_t *host)
{
    auto *p = impl(host);
    return p ? p->passthrough.close(host) : -EINVAL;
}

extern "C" int cb_get_rectified_stereo(cb_t *host, uint64_t after, cb_rectified_stereo *info,
                                        uint8_t *left, size_t lc, uint8_t *right, size_t rc)
{
    auto *object = impl(host);
    return object ? object->get_rectified(after, info, left, lc, right, rc) : -EINVAL;
}
extern "C" int cb_get_disparity(cb_t *host, uint64_t after, cb_disparity *info, uint16_t *d,
                                size_t dc, uint16_t *rgb, size_t cc)
{
    auto *p = impl(host);
    return p ? p->get_disparity(after, info, d, dc, rgb, cc) : -EINVAL;
}

namespace
{
template <class F> int slam_call(cb_t *host, F &&fn, bool start = true)
{
    auto *p = impl(host);
    if (!p)
        return -EINVAL;
    try
    {
        fn(*p->slam(start));
        return 0;
    }
    catch (const std::bad_alloc &)
    {
        return -ENOMEM;
    }
    catch (...)
    {
        return -EINVAL;
    }
}
template <class F> int slam_command(cb_t *host, F &&fn)
{
    auto *p = impl(host);
    if (!p)
        return -EINVAL;
    try
    {
        if (!p->slam()->command_ready())
            return -ENOTCONN;
    }
    catch (const std::bad_alloc &)
    {
        return -ENOMEM;
    }
    catch (...)
    {
        return -EINVAL;
    }
    return slam_call(host, std::forward<F>(fn));
}
int slam_json(cb_t *host, bool consume, char **out)
{
    if (!out)
        return -EINVAL;
    *out = nullptr;
    return slam_call(host,
                     [&](CbSlam &s)
                     {
                         const auto value =
                             (consume ? s.client().poll() : s.client().scene().snapshot()).dump();
                         auto *p = static_cast<char *>(std::malloc(value.size() + 1));
                         if (!p)
                             throw std::bad_alloc();
                         std::memcpy(p, value.c_str(), value.size() + 1);
                         *out = p;
                     });
}
} // namespace
extern "C" int cb_slam_start(cb_t *h, const cb_slam_options *o)
{
    return cb_slam_start_with_hfnet(h, o, 1);
}
extern "C" int cb_slam_start_with_hfnet(cb_t *h, const cb_slam_options *o, int use_hfnet)
{
    if (!o || !o->map_name || !*o->map_name || o->map_mode > 2 || (use_hfnet != 0 && use_hfnet != 1))
        return -EINVAL;
    int result = 0;
    const int status = slam_command(h,
                        [&](CbSlam &s)
                        {
                            if (!use_hfnet)
                            {
                                const auto capabilities = s.client().scene().snapshot().at("state").value("capabilities", svio::Json::array());
                                if (std::find(capabilities.begin(), capabilities.end(), "start_fast_orb") == capabilities.end())
                                {
                                    result = -ENOTSUP;
                                    return;
                                }
                            }
                            svio::Json args = {{"map_name", o->map_name},
                                               {"map_mode", o->map_mode == 0 ? "new" : o->map_mode == 1 ? "resume" : "localization"},
                                               {"dense_reconstruction", o->dense_reconstruction != 0}};
                            if (!use_hfnet)
                                args["use_hfnet"] = false;
                            s.client().command("START", std::move(args));
                        });
    return status ? status : result;
}
extern "C" int cb_slam_stop(cb_t *h)
{
    return slam_command(h, [](CbSlam &s) { s.client().command("STOP"); });
}
extern "C" int cb_slam_save_map(cb_t *h)
{
    return slam_command(h, [](CbSlam &s) { s.client().command("SAVE_MAP"); });
}
extern "C" int cb_slam_set_map_mode(cb_t *h, uint32_t mode)
{
    if (mode != CB_SLAM_RESUME && mode != CB_SLAM_LOCALIZATION)
        return -EINVAL;
    return slam_command(h, [&](CbSlam &s)
                        { s.client().command("SET_MAP_MODE",
                                             {{"map_mode", mode == CB_SLAM_RESUME ? "resume" : "localization"}}); });
}
extern "C" int cb_slam_set_processing(cb_t *h, int backend_enabled, int dense_reconstruction)
{
    return slam_command(h, [&](CbSlam &s)
                        { s.client().command("SET_PROCESSING",
                                             {{"backend_enabled", backend_enabled != 0},
                                              {"dense_reconstruction", backend_enabled != 0 && dense_reconstruction != 0}}); });
}
extern "C" int cb_slam_refresh_maps(cb_t *h)
{
    return slam_command(h, [](CbSlam &s) { s.client().refresh_maps(); });
}
extern "C" int cb_slam_set_elevator(cb_t *h, int enabled)
{
    return slam_command(h, [&](CbSlam &s)
                        { s.client().command("SET_ELEVATOR", {{"enabled", enabled != 0}}); });
}
extern "C" int cb_slam_subscribe(cb_t *h, int preview, int map)
{
    return slam_command(h, [&](CbSlam &s) { s.client().subscribe(preview != 0, map != 0); });
}
extern "C" int cb_slam_imu_upload_blocked(cb_t *h)
{
    int blocked = 0;
    const int result = slam_call(h, [&](CbSlam &s) { blocked = int(s.imu_blocked()); });
    return result ? result : blocked;
}
static cb_slam_pose sdk_pose(const svio::Pose &p, uint64_t timestamp)
{
    cb_slam_pose value{};
    value.run_id = p.context.run;
    value.epoch = p.context.epoch;
    value.timestamp_monotonic_ns = timestamp;
    value.frame_id = p.camera_frame;
    std::copy(p.position.begin(), p.position.end(), value.position);
    std::copy(p.velocity.begin(), p.velocity.end(), value.velocity);
    std::copy(p.quaternion.begin(), p.quaternion.end(), value.quaternion_xyzw);
    return value;
}
extern "C" int cb_slam_set_pose_callback(cb_t *h, cb_slam_pose_callback callback, void *user)
{
    return slam_call(h, [=](CbSlam &s)
    {
        auto &scene = s.client().scene();
        if (!callback)
            return scene.set_pose_observer({});
        scene.set_pose_observer([=](const svio::Pose &p, uint64_t timestamp)
        {
            const auto value = sdk_pose(p, timestamp);
            callback(&value, user);
        });
    }, callback != nullptr);
}
extern "C" int cb_slam_get_pose(cb_t *h, cb_slam_pose *out)
{
    if (!out)
        return -EINVAL;
    int result = -EAGAIN;
    const int rc = slam_call(h, [&](CbSlam &s)
    {
        svio::Pose pose;
        uint64_t timestamp;
        if (s.client().scene().latest_pose(pose, timestamp))
        {
            *out = sdk_pose(pose, timestamp);
            result = 0;
        }
    });
    return rc ? rc : result;
}
extern "C" int cb_slam_get_json(cb_t *h, char **out)
{
    return slam_json(h, false, out);
}
extern "C" int cb_slam_poll_json(cb_t *h, char **out)
{
    return slam_json(h, true, out);
}
extern "C" void cb_slam_free_json(char *p)
{
    std::free(p);
}
extern "C" int cb_slam_clear_view(cb_t *h)
{
    return slam_call(h, [](CbSlam &s) { s.client().scene().clear(); });
}

extern "C" int cb_get_calibration_status(cb_t *host, char *out, size_t capacity)
{
    auto *object = impl(host);
    return api_result([&] { return object ? object->calibration_status(out, capacity) : -EINVAL; });
}
extern "C" int cb_get_calibration_preview(cb_t *host, uint64_t after, cb_calibration_preview *info,
                                          uint8_t *jpeg, size_t *size)
{
    auto *object = impl(host);
    return api_result(
        [&] { return object ? object->calibration_preview(after, info, jpeg, size) : -EINVAL; });
}

extern "C" int cb_request_calibration_report(cb_t *host, enum cb_calibration_report_kind kind,
                                             uint32_t revision, uint32_t offset, uint64_t id)
{
    return api_result([&] {
        static const char *names[] = {"current", "joint", "imu"};
        if (kind < CB_CALIBRATION_REPORT_CURRENT || kind > CB_CALIBRATION_REPORT_IMU ||
            offset > 2 * 1024 * 1024)
            return -EINVAL;
        std::ostringstream json;
        json.imbue(std::locale::classic());
        json << "{\"action\":\"report\",\"kind\":\"" << names[kind]
             << "\",\"revision\":" << revision << ",\"offset\":" << offset << '}';
        const auto body = json.str();
        return cb_internal_request(host, CB_CALIBRATION_COMMAND,
                                   reinterpret_cast<const uint8_t *>(body.data()), body.size(), id);
    });
}

extern "C" int cb_get_epipolar_preview(cb_t *host, uint64_t after, cb_calibration_preview *info,
                                       char *json, size_t *json_size, uint8_t *jpeg, size_t *jpeg_size)
{
    auto *object = impl(host);
    return api_result([&] { return object ? object->epipolar_preview(after, info, json, json_size, jpeg, jpeg_size) : -EINVAL; });
}

// The device owns the supported models and target limits. Fall back to
// the original protocol only if the corresponding list was not advertised.
static const nlohmann::json *find_choice(const nlohmann::json &list, const char *field,
                                         const std::string &id)
{
    for (const auto &item : list)
        if (item.value(field, "") == id) return &item;
    return nullptr;
}

template<typename Options>
static int configure_target(cb_t *host, const Options *o, uint32_t type, uint32_t rows,
                            uint32_t cols, double spacing, uint32_t layout,
                            nlohmann::json &command, const char *model = nullptr, double size = 0)
{
    const bool chess = type == CB_TARGET_CHESSBOARD;
    const bool charuco = type == CB_TARGET_CHARUCO;
    if ((!charuco && !chess && type != CB_TARGET_APRILGRID) || (chess && model) ||
        !rows || !cols || rows > INT32_MAX || cols > INT32_MAX ||
        (model && (!std::isfinite(size) || size <= 0))) return -EINVAL;
    if (!cb_connected(host)) return -ENOTCONN;
    auto *runtime = impl(host);
    const auto caps = runtime->capabilities();
    const auto status = runtime->calibration_capabilities();
    const char *id = charuco ? "charuco" : chess ? "chessboard" : "aprilgrid";
    const auto legacy = nlohmann::json::object();
    const auto *target = &legacy;
    if (status.contains("calibration_targets")) {
        target = find_choice(status.at("calibration_targets"), "id", id);
        if (!target || !target->value(model ? "calibration" : "epipolar", true)) return -ENOTSUP;
    } else if ((chess && !(caps & CB_CAP_EPIPOLAR_CHESSBOARD)) ||
               (charuco && !(caps & CB_CAP_KB4_CHARUCO))) return -ENOTSUP;

    if (model) {
        if (status.contains("camera_models")) {
            if (!find_choice(status.at("camera_models"), "id", model)) return -ENOTSUP;
        } else if (std::strcmp(model, "triplesphere") &&
                   (std::strcmp(model, "kb4") || !(caps & CB_CAP_KB4_CHARUCO))) {
            return status.contains("heartbeat_ns") ? -ENOTSUP : -EAGAIN;
        }
        if (size > target->value("max_size_m", 2.0)) return -EINVAL;
        command["camera_model"] = model;
        command[charuco ? "square_size_m" : "tag_size_m"] = size;
    }
    command["target_type"] = id;
    command["rows"] = rows;
    command["cols"] = cols;
    const uint64_t count = uint64_t(rows) * cols;
    if (chess) {
        return std::min(rows, cols) >= target->value("min_dimension", 2u) &&
               count <= INT32_MAX ? 0 : -EINVAL;
    }
    if (!charuco) {
        if (count < target->value("min_markers", 2u) || count > target->value("max_markers", 587u) ||
            !std::isfinite(spacing) || spacing < 0 || spacing > target->value("max_spacing", 2.0))
            return -EINVAL;
        command["spacing"] = spacing;
        return 0;
    }
    if (std::min(rows, cols) < target->value("min_dimension", 3u) ||
        uint64_t(rows - 1) * (cols - 1) < target->value("min_inner_corners", 12u) ||
        ((cols & 1) && layout == CB_CHARUCO_AUTO)) return -EINVAL;
    if (target->contains("layouts")) {
        const auto &layouts = target->at("layouts");
        if (std::none_of(layouts.begin(), layouts.end(),
                         [layout](const auto &l) { return l.at("id") == layout; })) return -EINVAL;
    } else if (layout > CB_CHARUCO_TOP_LEFT_MARKER) return -EINVAL;
    command["charuco_layout"] = layout;
    const uint64_t markers = (count + (layout == CB_CHARUCO_TOP_LEFT_BLACK ? 0 : 1)) / 2;
    // Both option structures were extended at the end. Shorter callers
    // continue to request the original dictionary without supplying a name.
    if (o->struct_size < offsetof(Options, charuco_dictionary) + sizeof(o->charuco_dictionary) ||
        !o->charuco_dictionary[0])
        return markers <= 1000 ? 0 : -EINVAL;
    const auto &name = o->charuco_dictionary;
    if (!std::memchr(name, 0, sizeof(name))) return -EINVAL;
    if (!status.contains("heartbeat_ns")) return -EAGAIN;
    if (!status.contains("charuco_dictionaries")) return -ENOTSUP;
    const auto *dictionary = find_choice(status.at("charuco_dictionaries"), "name", name);
    if (!dictionary) return -ENOTSUP;
    if (markers > dictionary->value("max_markers", 0u)) return -EINVAL;
    command["dictionary"] = name;
    return 0;
}

extern "C" int cb_calibration_start_camera(cb_t *host, const cb_camera_calibration_options *o, uint64_t id)
{
    return api_result([&] {
        if (!o || o->struct_size < offsetof(cb_camera_calibration_options, charuco_dictionary))
            return -EINVAL;
        const bool named = o->struct_size >= offsetof(cb_camera_calibration_options, camera_model_id)
                           + sizeof(o->camera_model_id) && o->camera_model_id[0];
        if (named && !std::memchr(o->camera_model_id, 0, sizeof(o->camera_model_id))) return -EINVAL;
        if (!named && o->camera_model > CB_CALIBRATION_KB4) return -EINVAL;
        const char *model = named ? o->camera_model_id :
            (o->camera_model == CB_CALIBRATION_KB4 ? "kb4" : "triplesphere");
        nlohmann::json command = {{"action", "start_camera"}};
        const int rc = configure_target(host, o, o->target_type, o->rows, o->cols, o->tag_spacing,
                                        o->charuco_layout, command, model, o->size_metres);
        if (rc) return rc;
        const auto body = command.dump();
        return cb_internal_request(host, CB_CALIBRATION_COMMAND,
            reinterpret_cast<const uint8_t *>(body.data()), body.size(), id);
    });
}

extern "C" int cb_epipolar_command(cb_t *host, enum cb_epipolar_action action,
                                   const cb_epipolar_options *options, uint64_t id)
{
    return api_result([&] {
        if (!cb_connected(host)) return -ENOTCONN;
        cb_device_info device{}; device.struct_size = sizeof(device);
        const int info_status = cb_get_device_info(host, &device);
        if (info_status) return info_status;
        if (!(device.capabilities & CB_CAP_EPIPOLAR_VALIDATION)) return -ENOTSUP;
        static const char *names[] = {"epipolar_status", "epipolar_start", "epipolar_pause",
            "epipolar_resume", "epipolar_clear", "epipolar_stop"};
        if (action < CB_EPIPOLAR_STATUS || action > CB_EPIPOLAR_STOP) return -EINVAL;
        nlohmann::json command = {{"action", names[action]}};
        if (action == CB_EPIPOLAR_START) {
            if (!options || options->struct_size < offsetof(cb_epipolar_options, target_type)) return -EINVAL;
            const bool has_target = options->struct_size >= offsetof(cb_epipolar_options, charuco_dictionary);
            const uint32_t type = has_target ? options->target_type : uint32_t(CB_TARGET_APRILGRID);
            const uint32_t layout = has_target ? options->charuco_layout : uint32_t(CB_CHARUCO_AUTO);
            const int rc = configure_target(host, options, type, options->tag_rows, options->tag_cols,
                                            options->tag_spacing, layout, command);
            if (rc) return rc;
        }
        const auto body = command.dump();
        return cb_internal_request(host, CB_CALIBRATION_COMMAND,
            reinterpret_cast<const uint8_t *>(body.data()), body.size(), id);
    });
}

extern "C" int cb_calibration_command(cb_t *host, enum cb_calibration_action action,
                                      const cb_calibration_options *o, uint64_t id)
{
    if (action == CB_CALIBRATION_START_CAMERA) {
        if (!o) return -EINVAL;
        const cb_camera_calibration_options options{sizeof(cb_camera_calibration_options),
            CB_CALIBRATION_TRIPLE_SPHERE, CB_TARGET_APRILGRID, o->tag_rows, o->tag_cols,
            o->tag_size_metres, o->tag_spacing, CB_CHARUCO_AUTO, {}, {}};
        return cb_calibration_start_camera(host, &options, id);
    }
    return api_result([&] {
        static const char *names[] = {"status", "enter", "start_imu", "start_camera",
                                      "solve", "cancel", "leave"};
        if (action < CB_CALIBRATION_STATUS_QUERY || action > CB_CALIBRATION_LEAVE)
            return -EINVAL;
        const auto body = nlohmann::json({{"action", names[action]}}).dump();
        return cb_internal_request(host, CB_CALIBRATION_COMMAND,
            reinterpret_cast<const uint8_t *>(body.data()), body.size(), id);
    });
}
