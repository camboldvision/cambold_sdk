/* SPDX-License-Identifier: Apache-2.0 */

#include "cb_native_video.hpp"
#include "cb_transport.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <condition_variable>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <cwctype>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>
#ifdef __APPLE__
#include "cb_macos_usb_capture.hpp"
#include <chrono>
#include <condition_variable>
#endif

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <cfgmgr32.h>
#include <setupapi.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#else
extern "C"
{
#include <libuvc/libuvc.h>
}
#endif

namespace
{

constexpr uint16_t kDefaultVid = 0x2207;
constexpr uint16_t kDefaultPid = 0x0019;
constexpr unsigned int kDefaultPreferredWidth = 2160;
constexpr unsigned int kDefaultPreferredHeight = 1280;

uint16_t effective_vid(uint16_t vid) { return vid ? vid : kDefaultVid; }
uint16_t effective_pid(uint16_t pid) { return pid ? pid : kDefaultPid; }

std::string lowercase_ascii(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value;
}

std::string trim_ascii(const std::string &value)
{
    size_t begin = 0;
    while (begin < value.size() && std::isspace(static_cast<unsigned char>(value[begin])))
        ++begin;
    size_t end = value.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(value[end - 1])))
        --end;
    return value.substr(begin, end - begin);
}

bool selector_matches_desc(const CbDeviceDescriptor &desc, const std::string &selector)
{
    if (selector.empty())
        return true;
    const std::string target = lowercase_ascii(trim_ascii(selector));
    auto strip_prefix = [](const std::string &text, const char *prefix) -> std::string
    {
        const size_t len = std::strlen(prefix);
        return (text.size() > len && text.compare(0, len, prefix) == 0) ? text.substr(len) : text;
    };
    const std::string stripped_serial = strip_prefix(target, "serial:");
    const std::string stripped_usb = strip_prefix(target, "usb:");
    const std::string id_l = lowercase_ascii(desc.id);
    const std::string serial_l = lowercase_ascii(desc.serial);
    const std::string loc_l = lowercase_ascii(desc.location);
    if (!id_l.empty() && (target == id_l || stripped_serial == id_l || stripped_usb == id_l))
        return true;
    if (!serial_l.empty() && (target == serial_l || stripped_serial == serial_l))
        return true;
    if (!loc_l.empty() && (target == loc_l || stripped_usb == loc_l))
        return true;
    return false;
}

std::string format_vid_pid(uint16_t vid, uint16_t pid)
{
    char buffer[16]{};
    std::snprintf(buffer, sizeof(buffer), "%04x:%04x", static_cast<unsigned>(vid),
                  static_cast<unsigned>(pid));
    return buffer;
}

#ifndef _WIN32
const char *uvc_error_text(uvc_error_t error)
{
    return uvc_strerror(error);
}
#else
std::string hresult_text(HRESULT hr)
{
    char buffer[32]{};
    std::snprintf(buffer, sizeof(buffer), "HRESULT 0x%08lx", static_cast<unsigned long>(hr));
    return buffer;
}

bool get_symbolic_link_utf8(IMFAttributes *device, std::string *out)
{
    WCHAR *symbolic = nullptr;
    UINT32 symbolic_length = 0;
    if (FAILED(device->GetAllocatedString(
            MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &symbolic,
            &symbolic_length)))
        return false;
    const int needed =
        WideCharToMultiByte(CP_UTF8, 0, symbolic, static_cast<int>(symbolic_length), nullptr, 0,
                            nullptr, nullptr);
    std::string text;
    if (needed > 0)
    {
        text.resize(static_cast<size_t>(needed));
        WideCharToMultiByte(CP_UTF8, 0, symbolic, static_cast<int>(symbolic_length), &text[0],
                            needed, nullptr, nullptr);
    }
    CoTaskMemFree(symbolic);
    *out = std::move(text);
    return !out->empty();
}

bool parse_usb_symbolic_link(const std::string &symbolic, uint16_t vid, uint16_t pid,
                             std::string *out_instance_id)
{
    const std::string lower = lowercase_ascii(symbolic);
    const auto first = lower.find('#');
    if (first == std::string::npos)
        return false;
    const auto second = lower.find('#', first + 1);
    if (second == std::string::npos)
        return false;
    const auto third = lower.find('#', second + 1);
    if (third == std::string::npos)
        return false;

    const std::string hardware_id = lower.substr(first + 1, second - first - 1);
    char expected[32]{};
    std::snprintf(expected, sizeof(expected), "vid_%04x&pid_%04x", static_cast<unsigned>(vid),
                  static_cast<unsigned>(pid));
    const std::string identity(expected);
    if (hardware_id != identity &&
        hardware_id.compare(0, identity.size() + 1, identity + "&") != 0)
        return false;

    if (out_instance_id)
    {
        std::string instance = "USB\\" + symbolic.substr(first + 1, third - first - 1);
        std::replace(instance.begin(), instance.end(), '#', '\\');
        *out_instance_id = std::move(instance);
    }
    return true;
}

bool resolve_mf_parent_identity(const std::string &usb_instance_id, DEVINST *out_parent_devinst,
                                std::string *out_parent_serial)
{
    if (out_parent_devinst)
        *out_parent_devinst = 0;
    if (out_parent_serial)
        out_parent_serial->clear();

    DEVINST devinst = 0;
    std::string mutable_id = usb_instance_id;
    if (CM_Locate_DevNodeA(&devinst, &mutable_id[0], CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS)
        return false;

    DEVINST current = devinst;
    for (int depth = 0; depth < 3; ++depth)
    {
        char id_buf[512]{};
        if (CM_Get_Device_IDA(current, id_buf, sizeof(id_buf), 0) == CR_SUCCESS)
        {
            std::string id_str(id_buf);
            std::string upper = id_str;
            std::transform(upper.begin(), upper.end(), upper.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            if (upper.rfind("USB\\VID_", 0) == 0 && upper.find("&MI_") == std::string::npos)
            {
                if (out_parent_devinst)
                    *out_parent_devinst = current;
                const auto slash = id_str.rfind('\\');
                if (out_parent_serial && slash != std::string::npos && slash + 1 < id_str.size())
                {
                    std::string tail = trim_ascii(id_str.substr(slash + 1));
                    if (tail.find('&') == std::string::npos)
                        *out_parent_serial = std::move(tail);
                }
                return true;
            }
        }
        DEVINST parent = 0;
        if (CM_Get_Parent(&parent, current, 0) != CR_SUCCESS)
            break;
        current = parent;
    }
    return false;
}

bool is_target_device(IMFAttributes *device, uint16_t vid, uint16_t pid,
                      std::string *out_usb_instance_id)
{
    std::string symbolic;
    if (!get_symbolic_link_utf8(device, &symbolic))
        return false;
    return parse_usb_symbolic_link(symbolic, vid, pid, out_usb_instance_id);
}

// Media Foundation owns the callback after creation. It references only this
// mailbox, never the session or the application's frame callback.
struct MfSampleMailbox
{
    std::mutex mutex;
    std::condition_variable ready;
    bool stopped = false, completed = false;
    const bool trace = [] {
        const auto *mode = std::getenv("CB_VIDEO_DIAGNOSTICS");
        return mode && std::strcmp(mode, "all") == 0;
    }();
    LARGE_INTEGER received{};
    HRESULT status = S_OK;
    DWORD flags = 0;
    IMFSample *sample = nullptr;
    ~MfSampleMailbox() { if (sample) sample->Release(); }
};

class MfReaderCallback final : public IMFSourceReaderCallback
{
    std::atomic<ULONG> references_{1};
    std::shared_ptr<MfSampleMailbox> mailbox_;
  public:
    explicit MfReaderCallback(std::shared_ptr<MfSampleMailbox> mailbox) : mailbox_(std::move(mailbox)) {}
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID iid, void **object) override
    {
        if (!object) return E_POINTER;
        *object = nullptr;
        if (iid != IID_IUnknown && iid != __uuidof(IMFSourceReaderCallback)) return E_NOINTERFACE;
        *object = static_cast<IMFSourceReaderCallback *>(this);
        AddRef();
        return S_OK;
    }
    ULONG STDMETHODCALLTYPE AddRef() override { return ++references_; }
    ULONG STDMETHODCALLTYPE Release() override
    {
        const auto remaining = --references_;
        if (!remaining) delete this;
        return remaining;
    }
    HRESULT STDMETHODCALLTYPE OnReadSample(HRESULT status, DWORD, DWORD flags, LONGLONG, IMFSample *sample) override
    {
        LARGE_INTEGER received{};
        if (mailbox_->trace) QueryPerformanceCounter(&received);
        std::lock_guard<std::mutex> lock(mailbox_->mutex);
        if (mailbox_->stopped) return S_OK;
        if (mailbox_->sample) mailbox_->sample->Release();
        mailbox_->sample = sample;
        if (sample) sample->AddRef();
        mailbox_->received = received;
        mailbox_->status = status;
        mailbox_->flags = flags;
        mailbox_->completed = true;
        mailbox_->ready.notify_one();
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE OnFlush(DWORD) override { return S_OK; }
    HRESULT STDMETHODCALLTYPE OnEvent(DWORD, IMFMediaEvent *) override { return S_OK; }
};

struct NativeVideoMode
{
    IMFMediaType *type;
    UINT32 width;
    UINT32 height;
    UINT32 numerator;
    UINT32 denominator;
};

std::string video_mode_text(IMFMediaType *type)
{
    GUID subtype{};
    UINT32 width = 0, height = 0, numerator = 0, denominator = 0;
    type->GetGUID(MF_MT_SUBTYPE, &subtype);
    MFGetAttributeSize(type, MF_MT_FRAME_SIZE, &width, &height);
    MFGetAttributeRatio(type, MF_MT_FRAME_RATE, &numerator, &denominator);
    char format[5]{};
    for (unsigned int i = 0; i < 4; ++i)
    {
        const auto character = (subtype.Data1 >> (8 * i)) & 0xff;
        format[i] = character >= 32 && character <= 126 ? static_cast<char>(character) : '?';
    }
    return std::string(format) + " " + std::to_string(width) + "x" + std::to_string(height) +
           " @" + std::to_string(numerator) + "/" + std::to_string(denominator);
}

bool is_native_mode(IMFMediaType *type, bool mjpeg, UINT32 *out_width, UINT32 *out_height)
{
    GUID subtype{};
    UINT32 width = 0, height = 0;
    if (FAILED(type->GetGUID(MF_MT_SUBTYPE, &subtype)) ||
        subtype != (mjpeg ? MFVideoFormat_MJPG : MFVideoFormat_H264) ||
        FAILED(MFGetAttributeSize(type, MF_MT_FRAME_SIZE, &width, &height)) || !width || !height)
        return false;
    if (out_width)
        *out_width = width;
    if (out_height)
        *out_height = height;
    return true;
}

HRESULT check_current_mode(IMFSourceReader *reader, bool mjpeg, uint32_t *out_width, uint32_t *out_height)
{
    IMFMediaType *current = nullptr;
    HRESULT result = reader->GetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, &current);
    UINT32 width = 0, height = 0;
    if (SUCCEEDED(result) && !is_native_mode(current, mjpeg, &width, &height))
        result = MF_E_INVALIDMEDIATYPE;
    if (SUCCEEDED(result))
    {
        if (out_width)
            *out_width = width;
        if (out_height)
            *out_height = height;
    }
    if (current)
        current->Release();
    return result;
}

HRESULT configure_mode(IMFSourceReader *reader, bool mjpeg, uint32_t preferred_width, uint32_t preferred_height,
                        uint32_t *out_width, uint32_t *out_height, std::string *error)
{
    std::vector<NativeVideoMode> modes;
    std::string advertised;
    HRESULT enumeration_result = S_OK;
    for (DWORD index = 0;; ++index)
    {
        IMFMediaType *type = nullptr;
        enumeration_result =
            reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, index, &type);
        if (FAILED(enumeration_result))
            break;
        if (advertised.size() < 240)
        {
            if (!advertised.empty())
                advertised += ", ";
            advertised += video_mode_text(type);
        }
        UINT32 width = 0, height = 0;
        if (is_native_mode(type, mjpeg, &width, &height))
        {
            UINT32 numerator = 0, denominator = 0;
            MFGetAttributeRatio(type, MF_MT_FRAME_RATE, &numerator, &denominator);
            modes.push_back({type, width, height, numerator, denominator});
        }
        else
            type->Release();
    }
    if (modes.empty())
    {
        if (error)
        {
            *error = std::string("UVC did not advertise ") + (mjpeg ? "MJPEG" : "H264") + "; available: " +
                     (advertised.empty() ? "none" : advertised);
            if (enumeration_result != MF_E_NO_MORE_TYPES)
                *error += "; enumeration failed: " + hresult_text(enumeration_result);
        }
        return enumeration_result == MF_E_NO_MORE_TYPES ? MF_E_INVALIDMEDIATYPE
                                                        : enumeration_result;
    }

    const bool has_explicit_pref = preferred_width > 0 && preferred_height > 0;
    auto priority = [&](const NativeVideoMode &mode) -> int
    {
        if (has_explicit_pref && mode.width == preferred_width && mode.height == preferred_height)
            return 3;
        if (mode.width == kDefaultPreferredWidth && mode.height == kDefaultPreferredHeight)
            return 2;
        return 1;
    };
    std::stable_sort(modes.begin(), modes.end(),
                     [&](const NativeVideoMode &a, const NativeVideoMode &b)
                     {
                         const int pa = priority(a);
                         const int pb = priority(b);
                         if (pa != pb)
                             return pa > pb;
                         const uint64_t area_a = uint64_t(a.width) * a.height;
                         const uint64_t area_b = uint64_t(b.width) * b.height;
                         if (area_a != area_b)
                             return area_a > area_b;
                         const double rate_a =
                             a.denominator ? double(a.numerator) / a.denominator : 0;
                         const double rate_b =
                             b.denominator ? double(b.numerator) / b.denominator : 0;
                         return rate_a > rate_b;
                     });
    IMFSourceReaderEx *native_reader = nullptr;
    reader->QueryInterface(IID_PPV_ARGS(&native_reader));
    HRESULT result = MF_E_INVALIDMEDIATYPE;
    std::string attempts;
    for (const auto &mode : modes)
    {
        HRESULT native_result = E_NOINTERFACE;
        if (native_reader)
        {
            DWORD flags = 0;
            native_result = native_reader->SetNativeMediaType(
                MF_SOURCE_READER_FIRST_VIDEO_STREAM, mode.type, &flags);
        }
        result = SUCCEEDED(native_result)
                     ? check_current_mode(reader, mjpeg, out_width, out_height)
                     : native_result;
        if (FAILED(result))
        {
            result =
                reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, mode.type);
            if (SUCCEEDED(result))
                result = check_current_mode(reader, mjpeg, out_width, out_height);
        }
        if (SUCCEEDED(result))
            break;
        if (attempts.size() < 240)
        {
            if (!attempts.empty())
                attempts += ", ";
            attempts += std::to_string(mode.width) + "x" + std::to_string(mode.height) + "@" +
                        std::to_string(mode.numerator) + "/" + std::to_string(mode.denominator) +
                        "=" + hresult_text(result);
            if (native_reader && FAILED(native_result))
                attempts += " (native " + hresult_text(native_result) + ")";
        }
    }
    for (const auto &mode : modes)
        mode.type->Release();
    if (native_reader)
        native_reader->Release();
    if (FAILED(result) && error)
    {
        *error = "UVC video negotiation failed: " + hresult_text(result) +
                 "; modes tried: " + attempts;
        if (enumeration_result != MF_E_NO_MORE_TYPES)
            *error += "; enumeration failed: " + hresult_text(enumeration_result);
    }
    return result;
}
#endif

} // namespace

struct CbVideoSession::Impl
{
    Impl(FrameCallback callback_in, const Options &options_in)
        : callback(std::move(callback_in)), options(options_in)
    {
    }

    FrameCallback callback;
    Options options;
    bool mjpeg = false;

    bool parse_frame(const uint8_t *data, size_t size, Frame &out)
    {
        if (mjpeg)
        {
            out.jpeg = data;
            out.jpeg_size = size;
            return cb_parse_jpeg_metadata(data, size, &out);
        }
        out.h264 = data;
        out.h264_size = size;
        return cb_parse_h264_metadata(data, size, &out);
    }
    uint32_t negotiated_width = kDefaultPreferredWidth;
    uint32_t negotiated_height = kDefaultPreferredHeight;
#ifndef _WIN32
    uvc_context_t *context = nullptr;
    uvc_device_t *device = nullptr;
    uvc_device_handle_t *handle = nullptr;
    uvc_stream_ctrl_t stream_ctrl{};
#ifdef __APPLE__
    std::shared_ptr<CbMacUsbCapture> macos_capture;
    std::mutex first_mutex;
    std::condition_variable first_condition;
    bool first_received = false;
    bool invalid_metadata = false;
#endif
#else
    IMFSourceReader *reader = nullptr;
    std::shared_ptr<MfSampleMailbox> mailbox;
    std::thread capture_thread;
    std::atomic<bool> stop_requested{false};
    bool com_initialized = false;
    bool mf_initialized = false;
#endif
    std::atomic<bool> streaming{false};
    mutable std::mutex mutex;
    std::mutex lifecycle_mutex;

#ifndef _WIN32
    void close_uvc_locked()
    {
        if (handle)
        {
            uvc_stop_streaming(handle);
            uvc_close(handle);
            handle = nullptr;
        }
        streaming = false;
        if (device)
        {
            uvc_unref_device(device);
            device = nullptr;
        }
        if (context)
        {
            uvc_exit(context);
            context = nullptr;
        }
#ifdef __APPLE__
        // Restore the system driver only after all UVC/bulk handles are closed.
        macos_capture.reset();
#endif
    }

    static void frame_callback(uvc_frame_t *frame, void *user)
    {
        auto *self = static_cast<Impl *>(user);
        if (!self || !frame || !frame->data || frame->data_bytes == 0 ||
            frame->frame_format != (self->mjpeg ? UVC_FRAME_FORMAT_MJPEG : UVC_FRAME_FORMAT_H264))
            return;

        CbVideoSession::Frame output;
        const auto *data = static_cast<const uint8_t *>(frame->data);
        output.sequence = frame->sequence;
        output.width = frame->width;
        output.height = frame->height;
        const bool metadata = self->parse_frame(data, frame->data_bytes, output);
#ifdef __APPLE__
        if (!metadata || !(output.flags & 1U) || !output.timestamp_ns ||
            !output.width || !output.height)
        {
            std::lock_guard<std::mutex> lock(self->first_mutex);
            self->invalid_metadata = true;
            return;
        }
        {
            std::lock_guard<std::mutex> lock(self->first_mutex);
            self->first_received = true;
            self->first_condition.notify_all();
        }
#else
        if (!metadata) return;
#endif
        if (self->callback)
            self->callback(output);
    }
#else
    void capture_loop()
    {
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        const auto request_sample = [this]() {
            return reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0,
                                      nullptr, nullptr, nullptr, nullptr);
        };
        HRESULT result = stop_requested.load() ? E_ABORT : request_sample();
        while (SUCCEEDED(result) && !stop_requested.load(std::memory_order_acquire))
        {
            DWORD flags = 0;
            LARGE_INTEGER received{};
            IMFSample *sample = nullptr;
            {
                std::unique_lock<std::mutex> lock(mailbox->mutex);
                mailbox->ready.wait(lock, [this] { return mailbox->stopped || mailbox->completed; });
                if (mailbox->stopped) break;
                sample = mailbox->sample;
                mailbox->sample = nullptr;
                result = mailbox->status;
                flags = mailbox->flags;
                received = mailbox->received;
                mailbox->completed = false;
            }
            // Keep one read outstanding while dispatching this sample. Never
            // overwrite a completed sample or skip a callback for recorders.
            if (SUCCEEDED(result) && !(flags & (MF_SOURCE_READERF_ENDOFSTREAM | MF_SOURCE_READERF_ERROR))
                && !stop_requested.load())
                result = request_sample();
            if (sample)
            {
                IMFMediaBuffer *buffer = nullptr;
                DWORD count = 0;
                const HRESULT acquired = SUCCEEDED(sample->GetBufferCount(&count)) && count == 1
                    ? sample->GetBufferByIndex(0, &buffer)
                    : sample->ConvertToContiguousBuffer(&buffer);
                if (SUCCEEDED(acquired))
                {
                    BYTE *data = nullptr;
                    DWORD max_length = 0;
                    DWORD current_length = 0;
                    if (SUCCEEDED(buffer->Lock(&data, &max_length, &current_length)))
                    {
                        if (data && current_length > 0 && !stop_requested.load()) {
                            CbVideoSession::Frame output;
                            output.width = negotiated_width;
                            output.height = negotiated_height;
                            const bool valid = parse_frame(data, current_length, output);
                            LARGE_INTEGER dispatch{};
                            if (mailbox->trace) QueryPerformanceCounter(&dispatch);
                            if (valid && callback) callback(output);
                            if (mailbox->trace)
                                std::fprintf(stderr, "CB_RX trigger=%llu mid_ns=%llu bytes=%zu mf_qpc=%lld sdk_qpc=%lld\n",
                                    static_cast<unsigned long long>(output.sequence),
                                    static_cast<unsigned long long>(output.timestamp_ns), size_t(current_length),
                                    received.QuadPart, dispatch.QuadPart);
                        }
                        buffer->Unlock();
                    }
                    buffer->Release();
                }
                sample->Release();
            }
            if (flags & (MF_SOURCE_READERF_ENDOFSTREAM | MF_SOURCE_READERF_ERROR))
                break;
        }
        streaming = false;
        CoUninitialize();
    }

    bool start_media_foundation(std::string *error)
    {
        HRESULT result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        if (FAILED(result) && result != RPC_E_CHANGED_MODE)
        {
            if (error)
                *error = "Media Foundation COM initialization failed: " + hresult_text(result);
            return false;
        }
        com_initialized = result == S_OK || result == S_FALSE;
        result = MFStartup(MF_VERSION, MFSTARTUP_FULL);
        if (FAILED(result))
        {
            if (error)
                *error = "Media Foundation startup failed: " + hresult_text(result);
            if (com_initialized)
                CoUninitialize();
            com_initialized = false;
            return false;
        }
        mf_initialized = true;

        IMFAttributes *attributes = nullptr;
        IMFActivate **devices = nullptr;
        UINT32 count = 0;
        result = MFCreateAttributes(&attributes, 2);
        if (SUCCEEDED(result))
            result = attributes->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                                         MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        if (SUCCEEDED(result))
            result = MFEnumDeviceSources(attributes, &devices, &count);
        if (attributes)
            attributes->Release();
        if (FAILED(result))
        {
            if (error)
                *error = "UVC enumeration failed: " + hresult_text(result);
            MFShutdown();
            mf_initialized = false;
            if (com_initialized)
                CoUninitialize();
            com_initialized = false;
            return false;
        }

        const uint16_t vid = effective_vid(options.vendor_id);
        const uint16_t pid = effective_pid(options.product_id);
        const auto enumerated = CbTransport::enumerate(vid, pid);
        DEVINST target_parent_devinst = 0;
        std::string target_serial;
        bool has_target_desc = false;
        if (!options.device_id.empty())
        {
            for (const auto &desc : enumerated)
            {
                if (selector_matches_desc(desc, options.device_id))
                {
                    target_parent_devinst = static_cast<DEVINST>(desc.platform_id);
                    target_serial = desc.serial;
                    has_target_desc = true;
                    break;
                }
            }
        }

        std::vector<IMFActivate *> candidates;
        std::vector<IMFActivate *> matched;
        for (UINT32 i = 0; i < count; ++i)
        {
            std::string usb_instance;
            if (!is_target_device(devices[i], vid, pid, &usb_instance))
                continue;
            candidates.push_back(devices[i]);
            if (options.device_id.empty())
            {
                matched.push_back(devices[i]);
                continue;
            }
            DEVINST parent_devinst = 0;
            std::string parent_serial;
            (void)resolve_mf_parent_identity(usb_instance, &parent_devinst, &parent_serial);
            bool is_match = false;
            if (has_target_desc && target_parent_devinst && parent_devinst == target_parent_devinst)
                is_match = true;
            else if (!parent_serial.empty())
            {
                const std::string want = lowercase_ascii(trim_ascii(options.device_id));
                const std::string serial_l = lowercase_ascii(parent_serial);
                if (serial_l == want ||
                    (want.rfind("serial:", 0) == 0 && serial_l == want.substr(7)) ||
                    (!target_serial.empty() && serial_l == lowercase_ascii(target_serial)))
                    is_match = true;
            }
            if (is_match)
                matched.push_back(devices[i]);
        }

        IMFActivate *selected = nullptr;
        std::string selection_error;
        if (options.device_id.empty())
        {
            if (matched.size() > 1)
                selection_error = "Multiple CamBold UVC cameras found; specify device_id or host "
                                  "via cb_video_open_ex()";
            else if (matched.size() == 1)
            {
                selected = matched.front();
                selected->AddRef();
            }
        }
        else
        {
            if (matched.size() > 1)
                selection_error =
                    "Ambiguous device_id matches multiple CamBold UVC cameras; use USB location";
            else if (matched.size() == 1)
            {
                selected = matched.front();
                selected->AddRef();
            }
            else if (!candidates.empty())
            {
                selection_error = "Requested CamBold UVC camera (" + options.device_id +
                                  ") not found";
            }
        }
        for (UINT32 i = 0; i < count; ++i)
            devices[i]->Release();
        CoTaskMemFree(devices);
        if (!selected)
        {
            if (error)
                *error = !selection_error.empty()
                             ? selection_error
                             : ("CamBold UVC camera (USB " + format_vid_pid(vid, pid) +
                                ") not found");
            MFShutdown();
            mf_initialized = false;
            if (com_initialized)
                CoUninitialize();
            com_initialized = false;
            return false;
        }

        IMFMediaSource *source = nullptr;
        result = selected->ActivateObject(IID_PPV_ARGS(&source));
        selected->Release();
        IMFAttributes *reader_attributes = nullptr;
        if (SUCCEEDED(result))
            result = MFCreateAttributes(&reader_attributes, 3);
        if (SUCCEEDED(result))
            result = reader_attributes->SetUINT32(MF_READWRITE_DISABLE_CONVERTERS, TRUE);
        mailbox = std::make_shared<MfSampleMailbox>();
        auto *reader_callback = new MfReaderCallback(mailbox);
        if (SUCCEEDED(result))
            result = reader_attributes->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, reader_callback);
        reader_callback->Release();
        if (SUCCEEDED(result))
        {
            // MF_LOW_LATENCY from mfapi.h, also usable with SDK headers
            // targeting Windows 7 that omit the Windows 8 declaration.
            static constexpr GUID low_latency_key{0x9c27891a, 0xed7a, 0x40e1,
                {0x88, 0xe8, 0xb2, 0x27, 0x27, 0xa0, 0x24, 0xee}};
            const bool low_latency = SUCCEEDED(reader_attributes->SetUINT32(low_latency_key, TRUE));
            result = MFCreateSourceReaderFromMediaSource(source, reader_attributes, &reader);
            if (FAILED(result) && low_latency)
            {
                reader_attributes->DeleteItem(low_latency_key);
                result = MFCreateSourceReaderFromMediaSource(source, reader_attributes, &reader);
            }
        }
        if (reader_attributes)
            reader_attributes->Release();
        if (source)
            source->Release();
        if (FAILED(result))
        {
            if (error)
                *error = "Media Foundation could not open UVC camera: " + hresult_text(result);
            if (reader)
            {
                reader->Release();
                reader = nullptr;
            }
            MFShutdown();
            mf_initialized = false;
            if (com_initialized)
                CoUninitialize();
            com_initialized = false;
            return false;
        }

        mjpeg = false;
        result = configure_mode(reader, false, options.preferred_width, options.preferred_height,
                                 &negotiated_width, &negotiated_height, error);
        if (FAILED(result) && options.allow_mjpeg)
        {
            mjpeg = true;
            if (error) error->clear();
            result = configure_mode(reader, true, options.preferred_width, options.preferred_height,
                                    &negotiated_width, &negotiated_height, error);
        }
        if (SUCCEEDED(result))
        {
            result = reader->SetStreamSelection(MF_SOURCE_READER_FIRST_VIDEO_STREAM, TRUE);
            if (FAILED(result) && error)
                *error = "UVC video stream selection failed: " + hresult_text(result);
        }
        if (FAILED(result))
        {
            reader->Release();
            reader = nullptr;
            MFShutdown();
            mf_initialized = false;
            if (com_initialized)
                CoUninitialize();
            com_initialized = false;
            return false;
        }
        stop_requested.store(false, std::memory_order_release);
        streaming = true;
        capture_thread = std::thread(&Impl::capture_loop, this);
        return true;
    }
#endif

    bool start(std::string *error)
    {
        std::lock_guard<std::mutex> lifecycle(lifecycle_mutex);
#ifdef _WIN32
        // A stream can end on its own (unplug/error). Reap it before reopening.
        if (!streaming && reader) stop_impl();
#endif
        std::lock_guard<std::mutex> lock(mutex);
        if (streaming)
            return true;

#ifndef _WIN32
        const uint16_t vid = effective_vid(options.vendor_id);
        const uint16_t pid = effective_pid(options.product_id);
#ifdef __APPLE__
        macos_capture = CbMacUsbCapture::acquire(options.device_id, vid, pid, true, error);
        if (!macos_capture)
            return false;
#endif
        uvc_error_t result = uvc_init(&context, nullptr);
        if (result < 0)
        {
            if (error)
                *error = std::string("uvc_init: ") + uvc_error_text(result);
            context = nullptr;
            close_uvc_locked();
            return false;
        }

        int target_bus = -1;
        int target_addr = -1;
        std::string target_serial;
        if (!options.device_id.empty())
        {
            for (const auto &desc : CbTransport::enumerate(vid, pid))
            {
                if (selector_matches_desc(desc, options.device_id))
                {
                    target_bus = desc.bus_number;
                    target_addr = desc.device_address;
                    target_serial = desc.serial;
                    break;
                }
            }
        }

        uvc_device_t **dev_list = nullptr;
        result = uvc_get_device_list(context, &dev_list);
        if (result < 0 || !dev_list)
        {
            if (error)
                *error = std::string("uvc_get_device_list: ") + uvc_error_text(result);
            close_uvc_locked();
            return false;
        }

        std::vector<uvc_device_t *> matched;
        for (size_t i = 0; dev_list[i] != nullptr; ++i)
        {
            uvc_device_descriptor_t *desc = nullptr;
            if (uvc_get_device_descriptor(dev_list[i], &desc) != UVC_SUCCESS || !desc)
                continue;
            const bool id_match = (desc->idVendor == vid && desc->idProduct == pid);
            std::string dev_serial = desc->serialNumber ? desc->serialNumber : "";
            uvc_free_device_descriptor(desc);
            if (!id_match)
                continue;
            if (options.device_id.empty())
            {
                matched.push_back(dev_list[i]);
                continue;
            }
            const int bus = uvc_get_bus_number(dev_list[i]);
            const int addr = uvc_get_device_address(dev_list[i]);
            bool ok = false;
            if (target_bus >= 0 && bus == target_bus && addr == target_addr)
                ok = true;
            else if (!dev_serial.empty())
            {
                const std::string want = lowercase_ascii(trim_ascii(options.device_id));
                const std::string serial_l = lowercase_ascii(dev_serial);
                if (serial_l == want ||
                    (want.rfind("serial:", 0) == 0 && serial_l == want.substr(7)) ||
                    (!target_serial.empty() && serial_l == lowercase_ascii(target_serial)))
                    ok = true;
            }
            if (ok)
                matched.push_back(dev_list[i]);
        }

        if (matched.size() == 1)
        {
            device = matched.front();
            uvc_ref_device(device);
        }
        uvc_free_device_list(dev_list, 1);

        if (!device)
        {
            if (error)
            {
                if (matched.size() > 1)
                    *error = "Multiple CamBold UVC cameras found; specify device_id or host via "
                             "cb_video_open_ex()";
                else
                    *error = "UVC camera " + format_vid_pid(vid, pid) + " not found";
            }
            close_uvc_locked();
            return false;
        }

        result = uvc_open(device, &handle);
        if (result < 0)
        {
            if (error)
            {
                *error = std::string("uvc_open: ") + uvc_error_text(result) +
                         " (" + std::to_string(static_cast<int>(result)) + ")";
                if (result == UVC_ERROR_ACCESS || result == UVC_ERROR_BUSY)
                {
#ifdef __APPLE__
                    *error += "; macOS USB capture succeeded, but claiming the raw UVC interface failed";
#else
                    *error += "; check USB device permissions and close other camera applications";
#endif
                }
            }
            close_uvc_locked();
            return false;
        }

        struct UvcMode
        {
            uint32_t width;
            uint32_t height;
            bool jpeg = false;
        };
        std::vector<UvcMode> uvc_modes;
        for (const uvc_format_desc_t *fmt = uvc_get_format_descs(handle); fmt != nullptr;
             fmt = fmt->next)
        {
            const bool jpeg = fmt->bDescriptorSubtype == UVC_VS_FORMAT_MJPEG;
            if (!(jpeg && options.allow_mjpeg) &&
                (fmt->bDescriptorSubtype != UVC_VS_FORMAT_FRAME_BASED ||
                 std::memcmp(fmt->guidFormat, "H264", 4) != 0))
                continue;
            for (const uvc_frame_desc_t *frm = fmt->frame_descs; frm != nullptr; frm = frm->next)
            {
                if (frm->wWidth > 0 && frm->wHeight > 0)
                    uvc_modes.push_back({frm->wWidth, frm->wHeight, jpeg});
            }
        }
        if (uvc_modes.empty())
            uvc_modes.push_back({kDefaultPreferredWidth, kDefaultPreferredHeight});
        const bool has_explicit_pref = options.preferred_width > 0 && options.preferred_height > 0;
        auto mode_priority = [&](const UvcMode &m) -> int
        {
            if (has_explicit_pref && m.width == options.preferred_width &&
                m.height == options.preferred_height)
                return 3;
            if (m.width == kDefaultPreferredWidth && m.height == kDefaultPreferredHeight)
                return 2;
            return 1;
        };
        std::stable_sort(uvc_modes.begin(), uvc_modes.end(),
                         [&](const UvcMode &a, const UvcMode &b)
                         {
                             if (a.jpeg != b.jpeg) return !a.jpeg;
                             const int pa = mode_priority(a);
                             const int pb = mode_priority(b);
                             if (pa != pb)
                                 return pa > pb;
                             return uint64_t(a.width) * a.height > uint64_t(b.width) * b.height;
                         });

        result = UVC_ERROR_INVALID_MODE;
        for (const auto &m : uvc_modes)
        {
            mjpeg = m.jpeg;
            result = uvc_get_stream_ctrl_format_size(handle, &stream_ctrl,
                                                     mjpeg ? UVC_FRAME_FORMAT_MJPEG : UVC_FRAME_FORMAT_H264,
                                                     static_cast<int>(m.width),
                                                     static_cast<int>(m.height), 0);
            if (result >= 0)
            {
                negotiated_width = m.width;
                negotiated_height = m.height;
                break;
            }
        }
        if (result < 0)
        {
            if (error)
                *error = std::string(options.allow_mjpeg ? "UVC H264/MJPEG mode unavailable: "
                                                        : "UVC H264 mode unavailable: ") + uvc_error_text(result);
            close_uvc_locked();
            return false;
        }

#ifdef __APPLE__
        {
            std::lock_guard<std::mutex> first_lock(first_mutex);
            first_received = false;
            invalid_metadata = false;
        }
#endif
        result = uvc_start_streaming(handle, &stream_ctrl, frame_callback, this, 0);
        if (result < 0)
        {
            if (error)
                *error = std::string("uvc_start_streaming: ") + uvc_error_text(result);
            close_uvc_locked();
            return false;
        }
        streaming = true;
#ifdef __APPLE__
        bool received = false;
        {
            std::unique_lock<std::mutex> first_lock(first_mutex);
            received = first_condition.wait_for(first_lock, std::chrono::seconds(3),
                                                [this] { return first_received; });
            if (!received && error)
                *error = std::string("UVC ") + (mjpeg ? "MJPEG" : "H.264") +
                         (invalid_metadata ? " arrived without valid CamBold camera timestamp metadata"
                                           : " received no frame from libusb within 3 seconds");
        }
        if (!received)
        {
            close_uvc_locked();
            return false;
        }
#endif
        return true;
#else
        return start_media_foundation(error);
#endif
    }

    void stop()
    {
        std::lock_guard<std::mutex> lifecycle(lifecycle_mutex);
        stop_impl();
    }

    void stop_impl()
    {
#ifdef _WIN32
        const auto before = std::chrono::steady_clock::now();
        auto trace = [&](const char *stage) {
            if (std::getenv("CB_VIDEO_DIAGNOSTICS"))
                std::fprintf(stderr, "UVC_STOP %s %.3f ms\n", stage,
                    std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-before).count());
        };
        std::thread thread;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!streaming && !reader)
                return;
            stop_requested.store(true, std::memory_order_release);
            if (mailbox) {
                std::lock_guard<std::mutex> sample_lock(mailbox->mutex);
                mailbox->stopped = true;
                mailbox->ready.notify_one();
            }
            thread = std::move(capture_thread);
            streaming = false;
        }
        if (thread.joinable())
            thread.join();
        trace("join");
        // Joining is independent of frame arrival. Camera-driver teardown
        // runs on the control owner, outside the application's UI state lock.
        if (reader) reader->Flush(MF_SOURCE_READER_FIRST_VIDEO_STREAM);
        trace("flush");
        std::lock_guard<std::mutex> lock(mutex);
        if (reader)
            reader->Release();
        trace("release");
        reader = nullptr;
        mailbox.reset();
        if (mf_initialized)
            MFShutdown();
        trace("shutdown");
        mf_initialized = false;
        if (com_initialized)
            CoUninitialize();
        com_initialized = false;
#else
        std::lock_guard<std::mutex> lock(mutex);
        close_uvc_locked();
#endif
    }
};

CbVideoSession::CbVideoSession(FrameCallback callback)
    : impl_(new Impl(std::move(callback), Options{}))
{
}

CbVideoSession::CbVideoSession(FrameCallback callback, const Options &options)
    : impl_(new Impl(std::move(callback), options))
{
}

CbVideoSession::~CbVideoSession()
{
    if (impl_)
    {
        impl_->stop();
        delete impl_;
    }
}

bool CbVideoSession::start(std::string *error)
{
    return impl_->start(error);
}
void CbVideoSession::stop()
{
    impl_->stop();
}
bool CbVideoSession::running() const
{
    return impl_->streaming.load();
}
