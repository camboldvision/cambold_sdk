// SPDX-License-Identifier: Apache-2.0
#pragma once

// Application helper, not part of the SDK runtime. Keep one on each decoding
// thread. Every camera packet contains a complete, independent IDR picture.
#include <cstdint>
#include <cstring>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mferror.h>
#include <mftransform.h>
#include <wrl/client.h>
#else
extern "C" {
#include <libavcodec/avcodec.h>
}
#endif

class CameraH264Decoder {
public:
    static constexpr int width = 2160, height = 1280;
    CameraH264Decoder() = default;
    CameraH264Decoder(const CameraH264Decoder &) = delete;
    CameraH264Decoder &operator=(const CameraH264Decoder &) = delete;
    ~CameraH264Decoder() {
#ifdef _WIN32
        codec.Reset();
        if (mf) MFShutdown();
        if (SUCCEEDED(com)) CoUninitialize();
#else
        av_frame_free(&frame);
        avcodec_free_context(&codec);
#endif
    }

    // channels: 1 = luma, 3 = RGB, 4 = RGBA. Input uses full-range BT.601.
    bool decode(const std::vector<uint8_t> &au, std::vector<uint8_t> &pixels, int channels) {
        if (au.empty() || au.size() > 32u*1024*1024 ||
            (channels != 1 && channels != 3 && channels != 4)) return false;
        pixels.resize(size_t(width) * height * channels);
#ifdef _WIN32
        if (!codec && !init()) { codec.Reset(); return false; }
        if (!process(au, pixels.data(), channels)) { codec.Reset(); return false; }
        return true;
#else
        if (!codec) {
            const auto *decoder = avcodec_find_decoder(AV_CODEC_ID_H264);
            if (!decoder || !frame || !(codec = avcodec_alloc_context3(decoder))) return false;
            codec->thread_count = 1;
            codec->flags |= AV_CODEC_FLAG_LOW_DELAY;
            if (avcodec_open2(codec, decoder, nullptr) < 0) {
                avcodec_free_context(&codec);
                return false;
            }
        }
        AVPacket *packet = av_packet_alloc();
        if (!packet) return false;
        int status = av_new_packet(packet, int(au.size()));
        if (status == 0) {
            std::memcpy(packet->data, au.data(), au.size());
            status = avcodec_send_packet(codec, packet);
        }
        av_packet_free(&packet);
        if (status < 0 || avcodec_receive_frame(codec, frame) < 0) {
            avcodec_flush_buffers(codec);
            return false;
        }
        if (frame->width != width || frame->height != height ||
            (frame->format != AV_PIX_FMT_YUV420P && frame->format != AV_PIX_FMT_YUVJ420P))
            return false;
        convert(pixels.data(), channels, frame->data[0], frame->linesize[0],
                frame->data[1], frame->linesize[1], frame->data[2], frame->linesize[2], 1);
        return true;
#endif
    }
private:
    static uint8_t clip(int v) { return uint8_t(v < 0 ? 0 : v > 255 ? 255 : v); }
    static void convert(uint8_t *dst, int channels, const uint8_t *y, int sy,
                        const uint8_t *u, int su, const uint8_t *v, int sv, int step) {
        for (int row = 0; row < height; ++row, y += sy) {
            if (channels == 1) {
                std::memcpy(dst, y, width);
                dst += width;
                continue;
            }
            const auto *cb = u + (row/2)*su;
            const auto *cr = v + (row/2)*sv;
            for (int x = 0; x < width; x += 2, cb += step, cr += step) {
                int a = *cb - 128, b = *cr - 128;
                int r = (359*b+128)>>8, g = (128-88*a-183*b)>>8, blue = (454*a+128)>>8;
                for (int k = 0; k < 2; ++k, dst += channels) {
                    int l = y[x+k];
                    dst[0] = clip(l+r); dst[1] = clip(l+g); dst[2] = clip(l+blue);
                    if (channels == 4) dst[3] = 255;
                }
            }
        }
    }
#ifdef _WIN32
    template<class T> using Ptr = Microsoft::WRL::ComPtr<T>;
    HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    bool mf = (SUCCEEDED(com) || com == RPC_E_CHANGED_MODE) && SUCCEEDED(MFStartup(MF_VERSION, MFSTARTUP_LITE));
    Ptr<IMFTransform> codec;
    DWORD outputSize = 0;
    UINT32 stride = width;
    LONGLONG pts = 0;

    bool configureOutput() {
        for (DWORD i = 0; ; ++i) {
            Ptr<IMFMediaType> type;
            if (FAILED(codec->GetOutputAvailableType(0, i, &type))) return false;
            GUID id{};
            if (FAILED(type->GetGUID(MF_MT_SUBTYPE, &id)) || id != MFVideoFormat_NV12) continue;
            UINT32 w = 0, h = 0;
            if (FAILED(MFGetAttributeSize(type.Get(), MF_MT_FRAME_SIZE, &w, &h)) ||
                w != width || h != height || FAILED(codec->SetOutputType(0, type.Get(), 0))) return false;
            stride = MFGetAttributeUINT32(type.Get(), MF_MT_DEFAULT_STRIDE, width);
            MFT_OUTPUT_STREAM_INFO info{};
            if (stride < width || stride > 16384 || FAILED(codec->GetOutputStreamInfo(0, &info)))
                return false;
            outputSize = info.cbSize;
            return outputSize >= stride*height*3/2;
        }
    }
    bool init() {
        constexpr GUID h264 = {0x62ce7e72,0x4c71,0x4d20,{0xb1,0x5d,0x45,0x28,0x31,0xa8,0x7d,0x9d}};
        constexpr GUID latency = {0x9c27891a,0xed7a,0x40e1,{0x88,0xe8,0xb2,0x27,0x27,0xa0,0x24,0xee}};
        if (!mf || FAILED(CoCreateInstance(h264, nullptr, CLSCTX_INPROC_SERVER,
                                           IID_PPV_ARGS(codec.GetAddressOf())))) return false;
        Ptr<IMFAttributes> attrs;
        if (SUCCEEDED(codec->GetAttributes(&attrs))) attrs->SetUINT32(latency, TRUE);
        Ptr<IMFMediaType> type;
        return SUCCEEDED(MFCreateMediaType(&type)) &&
               SUCCEEDED(type->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video)) &&
               SUCCEEDED(type->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264)) &&
               SUCCEEDED(MFSetAttributeSize(type.Get(), MF_MT_FRAME_SIZE, width, height)) &&
               SUCCEEDED(MFSetAttributeRatio(type.Get(), MF_MT_FRAME_RATE, 30, 1)) &&
               SUCCEEDED(type->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive)) &&
               SUCCEEDED(codec->SetInputType(0, type.Get(), 0)) && configureOutput() &&
               SUCCEEDED(codec->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0)) &&
               SUCCEEDED(codec->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0));
    }
    static bool sample(Ptr<IMFSample> &s, DWORD size, const uint8_t *data = nullptr) {
        Ptr<IMFMediaBuffer> buf;
        if (FAILED(MFCreateSample(&s)) || FAILED(MFCreateMemoryBuffer(size, &buf)) ||
            FAILED(s->AddBuffer(buf.Get()))) return false;
        if (!data) return true;
        BYTE *bytes = nullptr;
        if (FAILED(buf->Lock(&bytes, nullptr, nullptr))) return false;
        std::memcpy(bytes, data, size);
        buf->Unlock();
        return SUCCEEDED(buf->SetCurrentLength(size));
    }
    bool process(const std::vector<uint8_t> &au, uint8_t *pixels, int channels) {
        Ptr<IMFSample> in;
        if (!sample(in, DWORD(au.size()), au.data())) return false;
        in->SetSampleTime(pts);
        in->SetSampleDuration(333333);
        in->SetUINT32(MFSampleExtension_CleanPoint, TRUE);
        pts += 333333;
        if (FAILED(codec->ProcessInput(0, in.Get(), 0))) return false;
        bool drained = false;
        for (int attempt = 0; attempt < 4; ++attempt) {
            Ptr<IMFSample> out;
            if (!sample(out, outputSize)) return false;
            MFT_OUTPUT_DATA_BUFFER result{};
            result.pSample = out.Get();
            DWORD status = 0;
            HRESULT hr = codec->ProcessOutput(0, 1, &result, &status);
            if (result.pEvents) result.pEvents->Release();
            if (hr == MF_E_TRANSFORM_STREAM_CHANGE && configureOutput()) continue;
            // Some Windows versions buffer a frame even in low-latency mode.
            // Drain before accepting another AU to keep timestamps exact.
            if (hr == MF_E_TRANSFORM_NEED_MORE_INPUT && !drained) {
                if (FAILED(codec->ProcessMessage(MFT_MESSAGE_COMMAND_DRAIN, 0))) return false;
                drained = true;
                continue;
            }
            Ptr<IMFMediaBuffer> buf;
            BYTE *bytes = nullptr;
            DWORD length = 0;
            if (FAILED(hr) || FAILED(out->ConvertToContiguousBuffer(&buf)) ||
                FAILED(buf->Lock(&bytes, nullptr, &length))) return false;
            const bool ok = length >= stride*height*3/2;
            if (ok) {
                const auto *uv = bytes + stride*height;
                convert(pixels, channels, bytes, stride, uv, stride, uv+1, stride, 2);
            }
            buf->Unlock();
            if (drained) {
                codec->ProcessMessage(MFT_MESSAGE_COMMAND_FLUSH, 0);
                codec->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0);
            }
            return ok;
        }
        return false;
    }
#else
    AVCodecContext *codec = nullptr;
    AVFrame *frame = av_frame_alloc();
#endif
};
