// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "cb_sdk.h"
#include <cstdint>
#include <memory>
#include <vector>
// USB framing and IMU decoding stay on the transport thread. Assembly is
// bounded to one image, consecutive offsets, one generation. Storage grows only with received, validated bytes.
class CbDisparityAssembler
{
    std::vector<uint8_t> bytes_;
    uint64_t id_ = 0;
    uint32_t generation_ = 0, total_ = 0;
    static uint32_t u32(const uint8_t *p)
    {
        return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
    }
    static uint64_t u64(const uint8_t *p)
    {
        return u32(p) | (uint64_t(u32(p + 4)) << 32);
    }

  public:
    static uint32_t crc32(const uint8_t *p, size_t n)
    {
        static const auto table = []()
        {
            std::vector<uint32_t> t(256);
            for (uint32_t i = 0; i < 256; ++i)
            {
                uint32_t c = i;
                for (int b = 0; b < 8; ++b)
                    c = (c >> 1) ^ (0xedb88320U & (0U - (c & 1)));
                t[i] = c;
            }
            return t;
        }();
        uint32_t c = 0xffffffffU;
        for (size_t i = 0; i < n; ++i)
            c = (c >> 8) ^ table[(c ^ p[i]) & 255];
        return c ^ 0xffffffffU;
    }
    void reset()
    {
        bytes_.clear();
        id_ = 0;
        generation_ = total_ = 0;
    }
    std::shared_ptr<std::vector<uint8_t>> accept(const uint8_t *p, size_t n, bool rectified = false)
    {
        if (!p || n <= 24)
        {
            reset();
            return {};
        }
        const uint64_t id = u64(p);
        const uint32_t gen = u32(p + 8), total = u32(p + 12), offset = u32(p + 16);
        const size_t length = n - 24;
        if (!id || total < 64 || total > 16u * 1024u * 1024u ||
            offset > total ||
            length > total - offset || crc32(p + 24, length) != u32(p + 20))
        {
            reset();
            return {};
        }
        if (offset == 0)
        {
            reset();
            id_ = id;
            generation_ = gen;
            total_ = total;
        }
        if (id != id_ || gen != generation_ || total != total_ || offset != bytes_.size())
        {
            reset();
            return {};
        }
        bytes_.insert(bytes_.end(), p + 24, p + n);
        if (!rectified && bytes_.size() >= 64)
        {
            const auto version = u32(bytes_.data());
            if (version < 2)
            {
                reset();
                return {};
            }
            if (version == 2 || bytes_.size() >= 80)
            {
                const uint32_t header = version == 2 ? 64u : u32(bytes_.data() + 76);
                const auto width = u32(bytes_.data() + 28), height = u32(bytes_.data() + 32);
                const bool bad_header =
                    (version == 3 && header != 80u) || (version >= 3 && header < 80u);
                const bool bad_total =
                    bad_header || total_ < header || !width || !height ||
                    width > ((total_ - header) / 4) / height ||
                    (version <= 3 && uint64_t(width) * height * 4 != total_ - header);
                if (bad_total)
                {
                    reset();
                    return {};
                }
            }
        }
        if (bytes_.size() != total_)
            return {};
        if ((!rectified && u32(bytes_.data() + 52) != CB_DISPARITY_FP16) ||
            u32(bytes_.data() + 4) != generation_ ||
            u64(bytes_.data() + 8) != id_)
        {
            reset();
            return {};
        }
        cb_disparity metadata{};
        cb_rectified_stereo pair{};
        if ((rectified ? cb_decode_rectified_stereo(bytes_.data(), bytes_.size(), &pair, nullptr, nullptr)
                       : cb_decode_disparity(bytes_.data(), bytes_.size(), &metadata, nullptr, nullptr)) != 0)
        {
            reset();
            return {};
        }
        auto result = std::make_shared<std::vector<uint8_t>>(std::move(bytes_));
        reset();
        return result;
    }
};
